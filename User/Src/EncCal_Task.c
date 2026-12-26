#include "EncCal_Task.h"

#if (ENC_CAL_MODE)

#include "MT6835.h"
#include "Encoder_Task.h"
#include "motor_openloop.h"
#include "DeBug_Uart.h"
#include "Key_Task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "stm32g4xx_hal.h"
#include <math.h>

#define CAL_SPEED_POLL_MS 100U
#define CAL_STABLE_MS 1000U
#define CAL_STATUS_POLL_MS 1000U
#define CAL_REPORT_MS 10000U
#define CAL_EEPROM_WAIT_MS 7000U
#define CAL_RUN_ACK_MS 5000U

#if (ENC_CAL_FREQ_CODE > 7U)
#error "ENC_CAL_FREQ_CODE must be between 0 and 7"
#endif
#if (OL_REV_TEST)
#error "Disable OL_REV_TEST for MT6835 self-calibration"
#endif

#define CAL_MIN_RPM ((float)(3200U >> ENC_CAL_FREQ_CODE))
#define CAL_MAX_RPM (2.0f * CAL_MIN_RPM)
_Static_assert(ENC_CAL_MOTOR_HZ >= 0.5f && ENC_CAL_MOTOR_HZ <= 30.0f &&
               ENC_CAL_MOTOR_HZ * 60.0f / MOTOR_POLE_PAIRS >= CAL_MIN_RPM &&
               ENC_CAL_MOTOR_HZ * 60.0f / MOTOR_POLE_PAIRS < CAL_MAX_RPM,
               "校准电频率与极对数、校准速度档不匹配");

typedef enum
{
  CAL_RESULT_SUCCESS,
  CAL_RESULT_FAILED,
  CAL_RESULT_TIMEOUT,
  CAL_RESULT_CANCELLED,
  CAL_RESULT_SPEED,
  CAL_RESULT_NO_RUN,
  CAL_RESULT_SPI_ERROR
} Cal_Result_t;

static uint8_t prepare_calibration(void);
static uint8_t request_calibration_motor(uint32_t *key_count_at_start);
static uint8_t motor_is_running(uint32_t key_count_at_start);
static uint8_t wait_for_calibration_speed(uint32_t key_count_at_start);
static Cal_Result_t wait_for_calibration(uint32_t key_count_at_start);
static void report_calibration_result(Cal_Result_t result);

void EncCal_Task(void *argument)
{
  (void)argument;
  uint32_t key_count_at_start = 0U;
  uint8_t motor_requested = 0U;
  Dbg_Printf("\r\n=== MT6835 self-calibration ===\r\n");

  // 自校准在本次上电期间执行一次，每个阶段失败后进入统一收尾。
  if (prepare_calibration() != 0U)
  {
    motor_requested = request_calibration_motor(&key_count_at_start);
    if (motor_requested != 0U)
    {
      char speed[DBG_VALUE_SIZE];
      Dbg_FormatFixed(speed, sizeof(speed), ENC_CAL_MOTOR_HZ, 1U);
      Dbg_Printf("CAL spinup f=%s Hz, observe %u ms\r\n", speed, (unsigned)ENC_CAL_SPINUP_MS);

      if (wait_for_calibration_speed(key_count_at_start) != 0U)
      {
        MT6835_CalEnable(1U);
        Cal_Result_t result = wait_for_calibration(key_count_at_start);
        // 不让失败日志阻塞停机。成功后仍保持原有的 7 s 保存时间。
        if (result != CAL_RESULT_SUCCESS)
        {
          MT6835_CalEnable(0U);
          Motor_OpenLoop_RequestStop();
          motor_requested = 0U;
        }
        report_calibration_result(result);
      }
      else
      {
        Motor_OpenLoop_RequestStop();
        motor_requested = 0U;
        Dbg_Printf("CAL speed check failed or motor stopped\r\n");
      }
    }
  }

  if (motor_requested != 0U)
  {
    MT6835_CalEnable(0U);
    // 电机任务按当前阶段处理停止请求。
    Motor_OpenLoop_RequestStop();
  }

  // 任务注册表仍持有此句柄，挂起后保留栈水位供遥测查询。
  while (1)
  {
    vTaskSuspend(NULL);
  }
}

static uint8_t prepare_calibration(void)
{
  uint8_t status;
  uint8_t frequency_code;

  // 先读取本次上电的校准状态，避免重复触发进行中的校准。
  if (MT6835_ReadCalStatus(&status) == 0U)
  {
    Dbg_Printf("CAL status read failed\r\n");
    return 0U;
  }
  if ((status == MT6835_CAL_SUCCEEDED) && (ENC_CAL_FORCE == 0))
  {
    Dbg_Printf("CAL already DONE in this power session, skip\r\n");
    return 0U;
  }
  if (status == MT6835_CAL_RUNNING)
  {
    Dbg_Printf("CAL already RUN in this power session, skip\r\n");
    return 0U;
  }

  // 配置速度区间并回读，确认芯片接受设置。
  MT6835_CalEnable(0U);
  if ((MT6835_SetAutoCalFreq(ENC_CAL_FREQ_CODE) == 0U) ||
      (MT6835_GetAutoCalFreq(&frequency_code) == 0U) ||
      (frequency_code != ENC_CAL_FREQ_CODE))
  {
    Dbg_Printf("CAL speed range configuration/readback failed\r\n");
    return 0U;
  }
  return 1U;
}

static uint8_t request_calibration_motor(uint32_t *key_count_at_start)
{
  uint8_t motor_requested = 0U;

  // 将空闲检查、按键计数记录和起转请求放在同一临界区。
  taskENTER_CRITICAL();
  if (g_ol_state == 0U)
  {
    *key_count_at_start = Key_GetPressCount();
    if (Motor_OpenLoop_RequestStart())
    {
      Motor_OpenLoop_SetFreq(ENC_CAL_MOTOR_HZ);
      motor_requested = 1U;
    }
  }
  taskEXIT_CRITICAL();

  if (motor_requested == 0U)
  {
    Dbg_Printf("CAL requires motor idle\r\n");
  }
  return motor_requested;
}

static uint8_t motor_is_running(uint32_t key_count_at_start)
{
  return ((Key_GetPressCount() == key_count_at_start) &&
          ((g_ol_state == 1U) || (g_ol_state == 2U))) ? 1U : 0U;
}

static bool speed_in_range(const Encoder_Data_t *data)
{
  const float magnitude = fabsf(data->rpm);
  const float raw = fabsf(data->rpm_raw);
  return g_ol_state == 2U && (uint32_t)(HAL_GetTick() - data->sample_ms) <= ENC_MAX_AGE_MS &&
         isfinite(magnitude) && isfinite(raw) && magnitude >= CAL_MIN_RPM && magnitude < CAL_MAX_RPM &&
         raw >= CAL_MIN_RPM && raw < CAL_MAX_RPM && data->rpm * data->rpm_raw > 0.0f;
}

static uint8_t wait_for_calibration_speed(uint32_t key_count_at_start)
{
  TickType_t start = xTaskGetTickCount();
  TickType_t now = start;
  TickType_t stable_since = start;
  uint8_t stable = 0U;
  Encoder_Data_t data;

  while ((TickType_t)(now - start) < pdMS_TO_TICKS(ENC_CAL_SPINUP_MS))
  {
    vTaskDelay(pdMS_TO_TICKS(CAL_SPEED_POLL_MS));
    now = xTaskGetTickCount();

    if (motor_is_running(key_count_at_start) == 0U)
    {
      return 0U;
    }

    // 无效、过期或超出目标范围的采样会中断稳定时间累计。
    if (!Encoder_GetData(&data))
    {
      stable = 0U;
      continue;
    }
    if (!speed_in_range(&data))
    {
      stable = 0U;
    }
    else if (stable == 0U)
    {
      stable = 1U;
      stable_since = now;
    }
  }

  return ((stable != 0U) &&
          ((TickType_t)(now - stable_since) >= pdMS_TO_TICKS(CAL_STABLE_MS))) ? 1U : 0U;
}

static Cal_Result_t wait_for_calibration(uint32_t key_count_at_start)
{
  TickType_t start = xTaskGetTickCount();
  TickType_t last_report = start;
  TickType_t last_status = start;
  uint32_t reversals = g_ol_reversals;
  uint8_t previous_status = 0xFFU;
  bool saw_run = false;
  Encoder_Data_t data;
  if (!Encoder_GetData(&data) || !speed_in_range(&data)) { return CAL_RESULT_SPEED; }
  const bool positive = data.rpm > 0.0f;
  uint32_t previous_count = data.sample_count;
  uint32_t previous_angle = data.angle21;
  TickType_t previous_tick = start;
  int64_t travel = 0;
  const uint32_t resets = data.fast_resets;

  for (;;)
  {
    uint8_t status;
    TickType_t now;

    vTaskDelay(pdMS_TO_TICKS(CAL_SPEED_POLL_MS));
    now = xTaskGetTickCount();

    if ((motor_is_running(key_count_at_start) == 0U) || (g_ol_reversals != reversals))
    {
      return CAL_RESULT_CANCELLED;
    }
    if (!Encoder_GetData(&data) || data.sample_count == previous_count ||
        data.fast_resets != resets || !speed_in_range(&data) || (data.rpm > 0.0f) != positive)
    {
      return CAL_RESULT_SPEED;
    }
    // 以连续的原始角增量复核圈数。过长间隔可能跨半圈，不能再靠最短差恢复方向。
    TickType_t elapsed = now - previous_tick;
    if ((float)elapsed * CAL_MAX_RPM >= 30.0f * configTICK_RATE_HZ)
    {
      return CAL_RESULT_SPEED;
    }
    int32_t delta = MT6835_DeltaCounts(data.angle21, previous_angle) * ENC_RPM_SIGN;
    int32_t directed = positive ? delta : -delta;
    if (directed <= 0) { return CAL_RESULT_SPEED; }
    travel += directed;
    previous_angle = data.angle21;
    previous_count = data.sample_count;
    previous_tick = now;
    if ((TickType_t)(now - last_status) < pdMS_TO_TICKS(CAL_STATUS_POLL_MS)) { continue; }
    last_status = now;
    if (MT6835_ReadCalStatus(&status) == 0U)
    {
      return CAL_RESULT_SPI_ERROR;
    }

    // 状态变化时立即报告，状态持续不变时按较长周期报告。
    if ((status != previous_status) ||
        ((TickType_t)(now - last_report) >= pdMS_TO_TICKS(CAL_REPORT_MS)))
    {
      char rpm[DBG_VALUE_SIZE];
      Dbg_FormatFixed(rpm, sizeof(rpm), Encoder_GetRpm(), 1U);
      Dbg_Printf("CAL st=%u(%s) elapsed=%lu s rpm=%s\r\n",
                 (unsigned)status, MT6835_CalStatusStr(status),
                 (unsigned long)((now - start) / configTICK_RATE_HZ), rpm);
      previous_status = status;
      last_report = now;
    }

    // 不能仅凭圈数推断成功，也不能把上次残留的 DONE 误报为本次成功。
    if (status == MT6835_CAL_RUNNING) { saw_run = true; }
    if (saw_run && status == MT6835_CAL_SUCCEEDED &&
        travel >= (int64_t)64 * MT6835_ANGLE_MAX) { return CAL_RESULT_SUCCESS; }
    if (status == MT6835_CAL_FAILED)
    {
      return CAL_RESULT_FAILED;
    }
    if (!saw_run && (TickType_t)(now - start) >= pdMS_TO_TICKS(CAL_RUN_ACK_MS))
    {
      return CAL_RESULT_NO_RUN;
    }
    if ((TickType_t)(now - start) >= pdMS_TO_TICKS(ENC_CAL_TIMEOUT_MS))
    {
      return CAL_RESULT_TIMEOUT;
    }
    //IDLE 可能出现在触发后的首次轮询，继续等待 RUN / FAIL / DONE
  }
}

static void report_calibration_result(Cal_Result_t result)
{
  // 成功后保持供电的等待时间用于芯片保存校准参数。
  switch (result)
  {
    case CAL_RESULT_SUCCESS:
      Dbg_Printf("CAL OK, keep power for 7 s\r\n");
      vTaskDelay(pdMS_TO_TICKS(CAL_EEPROM_WAIT_MS));
      Dbg_Printf("CAL saved. POWER CYCLE, set ENC_CAL_MODE=0 and reflash\r\n");
      break;
    case CAL_RESULT_FAILED:
      Dbg_Printf("CAL FAILED\r\n");
      break;
    case CAL_RESULT_TIMEOUT:
      Dbg_Printf("CAL TIMEOUT\r\n");
      break;
    case CAL_RESULT_CANCELLED:
      Dbg_Printf("CAL cancelled by motor stop, key request or reversal\r\n");
      break;
    case CAL_RESULT_SPEED:
      Dbg_Printf("CAL stopped: invalid encoder data or speed out of range\r\n");
      break;
    case CAL_RESULT_NO_RUN:
      Dbg_Printf("CAL stopped: no new RUN status observed\r\n");
      break;
    default:
      Dbg_Printf("CAL SPI read failed\r\n");
      break;
  }
}

#endif // ENC_CAL_MODE
