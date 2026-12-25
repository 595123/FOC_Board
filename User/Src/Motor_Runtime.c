// 公共安全启动、停止/故障判定与 FOC 试验收尾，避免各模式各自拼装控制顺序。
#include "Motor_Runtime.h"
#include "motor_openloop.h"
#include "DeBug_Uart.h"
#include "DRV8323.h"
#include "Current_Sense.h"
#include "Motor_Pwm.h"
#include "Motor_Requests.h"
#include "stm32g4xx_hal.h"
#include "math.h"
#include "FreeRTOS.h"
#include "task.h"

typedef struct
{
  float angle_deg;
  uint32_t count;
} RotorCheck_t;

// 用原始角而非滤波显示角。持续对照同一个起点，防止慢速转动被逐帧差分漏掉。
static uint8_t check_rotor(RotorCheck_t *check, bool first)
{
  Encoder_Data_t data;
  // 编码器断流时 rpm_raw 也可能为 0，必须同时检查有效位、时间戳和采样序号。
  if (!Encoder_GetData(&data) || !isfinite(data.angle_raw_deg) || !isfinite(data.rpm_raw) ||
      (data.angle_raw_deg < 0.0f) || (data.angle_raw_deg >= 360.0f) ||
      ((uint32_t)(HAL_GetTick() - data.sample_ms) > OL_ENCODER_MAX_AGE_MS) ||
      (!first && data.sample_count == check->count))
  {
    return CURRENT_SENSE_CAL_ENCODER;
  }
  if (first) { check->angle_deg = data.angle_raw_deg; }
  check->count = data.sample_count;
  float delta = fabsf(data.angle_raw_deg - check->angle_deg);
  if (delta > 180.0f) { delta = 360.0f - delta; }
  if ((delta > OL_STILL_MAX_DEG) || (fabsf(data.rpm_raw) > OL_STILL_MAX_RPM))
  {
    return CURRENT_SENSE_CAL_MOVING;
  }
  return CURRENT_SENSE_CAL_OK;
}

Motor_StartResult_t Motor_Runtime_Start(void)
{
  RotorCheck_t rotor = {0};
  uint32_t start_ms = HAL_GetTick();
  uint8_t result = check_rotor(&rotor, true);
  uint32_t zero_retry;
  // 未确认静止前保持 ENABLE 关闭，避免把滑行制动电流当成零点。
  while ((result == CURRENT_SENSE_CAL_OK) && ((uint32_t)(HAL_GetTick() - start_ms) < OL_STILL_MS))
  {
    vTaskDelay(pdMS_TO_TICKS(2U));
    if (Motor_Request_StopRequested()) { return MOTOR_START_CANCELLED; }
    result = check_rotor(&rotor, false);
  }
  if (result != CURRENT_SENSE_CAL_OK)
  {
    Current_Sense_CalibrationAbort(result);
    return MOTOR_START_NOT_STILL;
  }

  if (!Motor_Protection_Begin()) { return MOTOR_START_BLOCKED; }
  vTaskDelay(pdMS_TO_TICKS(2U)); // 等驱动完成唤醒，随后布防 nFAULT
  if (DRV8323_ArmFaultMonitor() == 0U) { return MOTOR_START_BLOCKED; }
  // 片内 CAL 短接放大器输入。必须先释放 CAL，再采集实际分流回路的零点。
  DRV8323_TrimCsa();
  result = CURRENT_SENSE_CAL_BUSY;
  for (zero_retry = 0U; zero_retry <= CURRENT_ZERO_RETRY_MAX; zero_retry++)
  {
    // 串口可能等待 DMA 和互斥量。先报告上一次失败，再开始新的 15 ms 校零窗口。
    if (zero_retry != 0U)
    {
      Dbg_Printf("MOT: zero retry %lu/%u after %s\r\n",
                 (unsigned long)zero_retry, (unsigned)CURRENT_ZERO_RETRY_MAX,
                 Current_Sense_CalResultStr(result));
      vTaskDelay(pdMS_TO_TICKS(2U));
      if (!Motor_Runtime_CheckAbort())
      {
        if (!Motor_Protection_Active()) { return MOTOR_START_BLOCKED; }
        Motor_Protection_End();
        return MOTOR_START_CANCELLED;
      }
      result = check_rotor(&rotor, false);
      if (result != CURRENT_SENSE_CAL_OK)
      {
        Current_Sense_CalibrationAbort(result);
        break;
      }
    }
    // 首次必须在 PWM 开始前建立窗口。重试期间保持三相零占空比。
    Current_Sense_CalibrationStart(true);
    if ((zero_retry == 0U) && (DRV8323_PwmStartAll() == 0U))
    {
      Current_Sense_CalibrationAbort(CURRENT_SENSE_CAL_FAULT);
      return MOTOR_START_BLOCKED;
    }

    // ADC1 中断连续工作。任务每约 2 ms 复核停机请求和转子位置，再决定是否提交。
    do
    {
      vTaskDelay(pdMS_TO_TICKS(2U));
      if (DRV8323_FaultActive()) { Motor_Protection_Trip(MOTOR_DRIVER_FAULT); }
      if (!Motor_Protection_Active()) { return MOTOR_START_BLOCKED; }
      if (Motor_Request_StopRequested())
      {
        Current_Sense_CalibrationAbort(CURRENT_SENSE_CAL_NONE);
        Motor_Protection_End();
        return MOTOR_START_CANCELLED;
      }
      result = check_rotor(&rotor, false);
      if (result != CURRENT_SENSE_CAL_OK)
      {
        Current_Sense_CalibrationAbort(result);
        break;
      }
      result = Current_Sense_CalibrationPoll();
    } while (result == CURRENT_SENSE_CAL_BUSY);

    if ((result != CURRENT_SENSE_CAL_UNSTABLE) ||
        (zero_retry >= CURRENT_ZERO_RETRY_MAX))
    {
      break;
    }
  }

  if (result != CURRENT_SENSE_CAL_OK)
  {
    Motor_Protection_Trip(result == CURRENT_SENSE_CAL_TIMEOUT ? MOTOR_CURRENT_ADC : MOTOR_ZERO_FAULT);
    return MOTOR_START_BLOCKED;
  }

  // 仍保持三相零占空比，等待按新零点换算的首个有效序列。
  vTaskDelay(pdMS_TO_TICKS(2U));
  if (DRV8323_FaultActive()) { Motor_Protection_Trip(MOTOR_DRIVER_FAULT); }
  if (!Motor_Protection_Active()) { return MOTOR_START_BLOCKED; }
  if (Motor_Request_StopRequested())
  {
    Motor_Protection_End();
    return MOTOR_START_CANCELLED;
  }
  return Motor_Protection_RequireCurrent() ? MOTOR_START_READY : MOTOR_START_BLOCKED;
}

/* 计算两个机械角之间的最短有符号差值，范围为 [-180, 180] 度。 */
float Motor_Runtime_AngleDeltaDeg(float current_deg, float previous_deg)
{
  float delta = current_deg - previous_deg;

  if (delta > 180.0f)
  {
    delta -= 360.0f;
  }
  else if (delta < -180.0f)
  {
    delta += 360.0f;
  }
  return delta;
}

// 统一检查停止请求、驱动故障和保护状态，不等待也不打印，可供各 1 ms 控制循环调用。
// 顺序固定：先处理 nFAULT，再检查保护是否仍激活，最后才消费停止请求。
uint8_t Motor_Runtime_CheckAbort(void)
{
  if (DRV8323_FaultActive() != 0U)
  {
    Motor_Protection_Trip(MOTOR_DRIVER_FAULT);
    return 0U;
  }
  if (!Motor_Protection_Active())
  {
    return 0U;
  }
  if (Motor_Request_StopRequested())
  {
    return 0U;
  }
  return 1U;
}

// FOC 闭环试验公共启动前检查，请求出队时已置忙，这里核对板级、ADC 和 RAM 标定。
Motor_Fault_t Motor_Runtime_FocTestPrepare(Encoder_FocCalibration_t *calibration)
{
  Motor_Fault_t fault = Motor_Protection_BoardStatus();

  if ((fault == MOTOR_OK) && (Current_Sense_IsAdcReady() == 0U))
  {
    fault = MOTOR_CURRENT_ADC;
  }
  if (!Encoder_GetFocCalibration(calibration))
  {
    fault = MOTOR_ZERO_FAULT;
  }
  if (fault != MOTOR_OK)
  {
    g_ol_state = 3U;
  }
  return fault;
}

// 所有 FOC 试验正常退出、超速、取消或保护停机后都走同一条安全收尾路径。
Motor_Fault_t Motor_Runtime_FocTestFinish(void)
{
  Motor_Fault_t fault;

  if (Motor_Protection_Active())
  {
    // 三低侧零占空比短接制动约 100 ms，再关闭驱动并记录最终故障状态。
    Motor_Pwm_WriteCompare(0U, 0U, 0U);
    vTaskDelay(pdMS_TO_TICKS(100U));
    if (DRV8323_FaultActive() != 0U)
    {
      Motor_Protection_Trip(MOTOR_DRIVER_FAULT);
    }
  }
  Motor_Protection_End();
  // 制动期间按下的停止键也必须消费，避免返回空闲后被当成下一次启动。
  (void)Motor_Request_StopRequested();
  fault = Motor_Protection_Fault();
  g_ol_freq_mhz = 0;
  g_ol_state = (fault == MOTOR_OK) ? 0U : 3U;
  return fault;
}
