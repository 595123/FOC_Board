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
#define CAL_MAX_SAMPLE_AGE_MS 100U

#if (ENC_CAL_FREQ_CODE > 7U)
#error "ENC_CAL_FREQ_CODE must be between 0 and 7"
#endif

typedef enum
{
  CAL_RESULT_SUCCESS,
  CAL_RESULT_FAILED,
  CAL_RESULT_TIMEOUT,
  CAL_RESULT_CANCELLED,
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
        report_calibration_result(wait_for_calibration(key_count_at_start));
      }
      else
      {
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
    Motor_OpenLoop_SetFreq(ENC_CAL_MOTOR_HZ);
    Motor_OpenLoop_RequestStart();
    motor_requested = 1U;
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

static uint8_t wait_for_calibration_speed(uint32_t key_count_at_start)
{
  const float minimum_rpm = (float)(3200U >> ENC_CAL_FREQ_CODE);
  const float maximum_rpm = 2.0f * minimum_rpm;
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
    float rpm = fabsf(data.rpm);
    uint8_t in_range = (((uint32_t)(HAL_GetTick() - data.sample_ms) <= CAL_MAX_SAMPLE_AGE_MS) &&
                        (g_ol_state == 2U) &&
                        (rpm >= minimum_rpm) && (rpm < maximum_rpm)) ? 1U : 0U;

    if (in_range == 0U)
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
  uint32_t reversals = g_ol_reversals;
  uint8_t previous_status = 0xFFU;

  for (;;)
  {
    uint8_t status;
    TickType_t now;

    vTaskDelay(pdMS_TO_TICKS(CAL_STATUS_POLL_MS));
    now = xTaskGetTickCount();

    if ((motor_is_running(key_count_at_start) == 0U) || (g_ol_reversals != reversals))
    {
      return CAL_RESULT_CANCELLED;
    }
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

    if (status == MT6835_CAL_SUCCEEDED)
    {
      return CAL_RESULT_SUCCESS;
    }
    if (status == MT6835_CAL_FAILED)
    {
      return CAL_RESULT_FAILED;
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
    default:
      Dbg_Printf("CAL SPI read failed\r\n");
      break;
  }
}

#endif // ENC_CAL_MODE
