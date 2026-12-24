// 电机任务总调度：保留历史文件名与公共入口，实际执行与控制细节已拆到独立模块。
// 普通 V/f 见 Foc_Vf.c；标定/低压验证见 Enc_FocCommissioning.c；旧电流诊断见 Foc_Diagnostics.c。
// PWM、共享启动/安全收尾、请求单槽分别见 Motor_Pwm.c、Motor_Runtime.c、Motor_Requests.c。
// 串口文本只在 Foc_Report.c 组装；本文件保留速度试验运行器、故障分派和新一轮低速测试编排。
#include "motor_openloop.h"
#include "DeBug_Uart.h"
#include "Motor_Protection.h"
#include "Current_Sense.h"
#include "Encoder_Task.h"
#include "Foc_Current.h"
#include "Foc_Speed.h"
#include "Foc_Report.h"
#include "Foc_Diagnostics.h"
#include "Enc_FocCommissioning.h"
#include "Foc_Vf.h"
#include "Motor_Pwm.h"
#include "Motor_Runtime.h"
#include "Motor_Requests.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>

// 阅读顺序：先读运行的对外状态，再读 run_foc_speed_test 的 1 ms 时序，最后看任务分派。
// 每个模式都遵循“准备检查 -> 运行器 -> 统一收尾 -> 报告”，控制台只排请求。

_Static_assert(MOTOR_POLE_PAIRS > 0U, "标定位置数必须为正，才能覆盖整圈机械稳定点");
volatile uint32_t g_ol_state     = 0U;
volatile uint32_t g_ol_faults    = 0U;
volatile uint32_t g_ol_reversals = 0U;
volatile int32_t  g_ol_freq_mhz  = 0;    /* 当前电频率，单位 mHz（负 = 反转） */

static Foc_Test_Result_t run_foc_speed_test(Foc_Speed_Test_Stats_t *stats);

// 有限时长的低速速度试验：目标缓慢上升，Pid.c 的 PI 输出 Iq，允许负 Iq 制动。
// 原始编码器角已在 10 kHz 中断中生成 rpm_fast，本函数只按 1 ms 节拍读取和调节。
static Foc_Test_Result_t run_foc_speed_test(Foc_Speed_Test_Stats_t *stats)
{
  const uint32_t ramp_ms = FOC_SPEED_TEST_RAMP_MS;
  const uint32_t active_ms = ramp_ms + FOC_SPEED_TEST_HOLD_MS;
  const uint32_t total_ms = active_ms + FOC_SPEED_TEST_ZERO_MS;
  Motor_StartResult_t started;
  Foc_Test_Result_t result = FOC_TEST_RESULT_OK;
  Foc_Current_Data_t foc = {0};
  Foc_Speed_Data_t speed = {0};
  TickType_t next;
  uint32_t last_fast_count = 0U;
  uint8_t have_fast_count = 0U;
  uint32_t fast_stale_count = 0U;
  uint32_t last_foc_count = 0xFFFFFFFFU;
  uint32_t foc_stale_count = 0U;
  uint32_t run_elapsed = 0U;
  uint32_t rise_ms = UINT32_MAX;
  uint8_t speed_disabled = 0U;
  float run_rpm = 0.0f;
  float run_raw_rpm = 0.0f;
  float peak_rpm = 0.0f;
  float sum_rpm = 0.0f;
  float sum_error_sq = 0.0f;
  float sum_iq_ref = 0.0f;
  float integral_at_active_end = 0.0f;
  float hold_min_rpm = 0.0f;
  float hold_max_rpm = 0.0f;
  float iq_ref_min = 0.0f;
  float iq_ref_max = 0.0f;
  uint32_t hold_samples = 0U;

  if (stats == NULL)
  {
    return FOC_TEST_RESULT_START_FAILED;
  }
  *stats = (Foc_Speed_Test_Stats_t){0};
  stats->target_rpm = FOC_SPEED_TEST_TARGET_RPM;
  stats->rise_ms = UINT32_MAX;

  started = Motor_Runtime_Start();
  if (started == MOTOR_START_CANCELLED) { return FOC_TEST_RESULT_CANCELLED; }
  if (started != MOTOR_START_READY)
  {
    return (started == MOTOR_START_BLOCKED && !Motor_Protection_Active()) ?
           FOC_TEST_RESULT_PROTECTION : FOC_TEST_RESULT_START_FAILED;
  }
  if (Foc_Current_Start(0.0f, 0.0f) == 0U) { return FOC_TEST_RESULT_START_FAILED; }
  Foc_Speed_Begin();

  next = xTaskGetTickCount();
  for (uint32_t elapsed = 0U; elapsed < total_ms; elapsed++)
  {
    float target_rpm = 0.0f;
    float iq_ref = 0.0f;
    Encoder_Data_t encoder;

    if (Motor_Runtime_CheckAbort() == 0U)
    {
      result = (Motor_Protection_Active() != 0U) ?
               FOC_TEST_RESULT_CANCELLED : FOC_TEST_RESULT_PROTECTION;
      break;
    }
    if (!Encoder_GetData(&encoder) || (encoder.valid == 0U) ||
        ((uint32_t)(HAL_GetTick() - encoder.sample_ms) > OL_ENCODER_MAX_AGE_MS) ||
        !isfinite(encoder.angle_raw_deg) || !isfinite(encoder.rpm_fast) ||
        !isfinite(encoder.rpm_raw))
    {
      result = FOC_TEST_RESULT_ENCODER_FAILED;
      break;
    }
    if (have_fast_count == 0U)
    {
      last_fast_count = encoder.rpm_fast_count;
      have_fast_count = 1U;
    }
    else if (encoder.rpm_fast_count == last_fast_count)
    {
      fast_stale_count++;
      if (fast_stale_count >= FOC_SPEED_FAST_STALE_LIMIT)
      {
        result = FOC_TEST_RESULT_ENCODER_FAILED;
        break;
      }
    }
    else
    {
      last_fast_count = encoder.rpm_fast_count;
      fast_stale_count = 0U;
    }

    run_elapsed = elapsed;
    run_rpm = encoder.rpm_fast;
    run_raw_rpm = encoder.rpm_raw;
    // rpm_fast 是主反馈；rpm_raw 是同一编码器的较慢窗口，只作交叉检查，不是独立传感器。
    if ((fabsf(encoder.rpm_fast) > FOC_SPEED_TEST_MAX_RPM) ||
        (fabsf(encoder.rpm_raw) > FOC_SPEED_TEST_MAX_RPM))
    {
      result = FOC_TEST_RESULT_OVERSPEED;
      break;
    }
    if (encoder.rpm_fast > peak_rpm)
    {
      peak_rpm = encoder.rpm_fast;
    }

    if (elapsed < active_ms)
    {
      if (elapsed < ramp_ms)
      {
        target_rpm = FOC_SPEED_TEST_TARGET_RPM * (float)(elapsed + 1U) / (float)ramp_ms;
      }
      else
      {
        target_rpm = FOC_SPEED_TEST_TARGET_RPM;
      }
      iq_ref = Foc_Speed_Update(target_rpm, encoder.rpm_fast);
      if (!isfinite(iq_ref))
      {
        result = FOC_TEST_RESULT_START_FAILED;
        break;
      }
    }
    else
    {
      if (speed_disabled == 0U)
      {
        // Disable 会清零发布状态，所以先保存保持结束时的积分项用于汇总；
        // 随后撤销外环，后续只让电流内环维持零电流。
        Foc_Speed_GetData(&speed);
        integral_at_active_end = speed.i_output_a;
        Foc_Speed_Disable();
        speed_disabled = 1U;
      }
    }

    if (Foc_Current_SetReference(0.0f, iq_ref) == 0U)
    {
      result = FOC_TEST_RESULT_START_FAILED;
      break;
    }
    if (!Foc_Current_GetData(&foc))
    {
      result = FOC_TEST_RESULT_PROTECTION;
      break;
    }
    if (foc.sample_count == last_foc_count)
    {
      foc_stale_count++;
      if (foc_stale_count >= 5U)
      {
        result = FOC_TEST_RESULT_ENCODER_FAILED;
        break;
      }
    }
    else
    {
      foc_stale_count = 0U;
      last_foc_count = foc.sample_count;
    }

    if ((rise_ms == UINT32_MAX) && (elapsed < active_ms) &&
        (encoder.rpm_fast >= (0.9f * FOC_SPEED_TEST_TARGET_RPM)) &&
        (FOC_SPEED_TEST_TARGET_RPM > 0.0f))
    {
      rise_ms = elapsed;
    }
    if ((elapsed >= ramp_ms) && (elapsed < active_ms))
    {
      float error_rpm = target_rpm - encoder.rpm_fast;

      if (hold_samples == 0U)
      {
        hold_min_rpm = encoder.rpm_fast;
        hold_max_rpm = encoder.rpm_fast;
        iq_ref_min = iq_ref;
        iq_ref_max = iq_ref;
      }
      else
      {
        if (encoder.rpm_fast < hold_min_rpm) { hold_min_rpm = encoder.rpm_fast; }
        if (encoder.rpm_fast > hold_max_rpm) { hold_max_rpm = encoder.rpm_fast; }
        if (iq_ref < iq_ref_min) { iq_ref_min = iq_ref; }
        if (iq_ref > iq_ref_max) { iq_ref_max = iq_ref; }
      }
      sum_rpm += encoder.rpm_fast;
      sum_error_sq += error_rpm * error_rpm;
      sum_iq_ref += iq_ref;
      hold_samples++;
    }
    (void)xTaskDelayUntil(&next, pdMS_TO_TICKS(1U));
  }

  (void)Foc_Current_GetData(&foc);
  Foc_Speed_GetData(&speed);
  stats->peak_rpm = peak_rpm;
  stats->overshoot_rpm = (peak_rpm > FOC_SPEED_TEST_TARGET_RPM) ?
                         (peak_rpm - FOC_SPEED_TEST_TARGET_RPM) : 0.0f;
  stats->iq_ref_min_a = iq_ref_min;
  stats->iq_ref_max_a = iq_ref_max;
  stats->i_integral_end_a = integral_at_active_end;
  stats->rise_ms = rise_ms;
  stats->hold_samples = hold_samples;
  stats->speed_limit_cycles = speed.limit_cycles;
  stats->saturated_cycles = foc.saturated_cycles;
  stats->isr_cycles_max = foc.isr_cycles_max;
  stats->exit_rpm = run_rpm;
  stats->exit_raw_rpm = run_raw_rpm;
  stats->peak_phase_a = foc.peak_phase_a;
  stats->elapsed_ms = (result == FOC_TEST_RESULT_OK) ? total_ms : run_elapsed;
  if (hold_samples > 0U)
  {
    float count = (float)hold_samples;
    stats->hold_mean_rpm = sum_rpm / count;
    stats->hold_rms_error_rpm = sqrtf(sum_error_sq / count);
    stats->hold_min_rpm = hold_min_rpm;
    stats->hold_max_rpm = hold_max_rpm;
    stats->iq_ref_mean_a = sum_iq_ref / count;
  }
  Foc_Speed_Disable();
  Foc_Current_Stop();
  Motor_Pwm_WriteCompare(0U, 0U, 0U);
  return result;
}

void Motor_OpenLoop_Task(void *argument)
{
  (void)argument;

  for (;;)
  {
    Motor_Request_t request;

    /* 待机时等待实体按键、普通启动请求或编码器标定请求。 */
    do
    {
      request = Motor_Request_Take(0U);
      if ((request == MOTOR_REQUEST_NONE) || (request == MOTOR_REQUEST_STOP))
      {
        vTaskDelay(pdMS_TO_TICKS(10U));
      }
    } while ((request != MOTOR_REQUEST_START) &&
             (request != MOTOR_REQUEST_FOC_CAL) &&
             (request != MOTOR_REQUEST_FOC_VERIFY) &&
             (request != MOTOR_REQUEST_FOC_CURRENT) &&
             (request != MOTOR_REQUEST_FOC_IQ_STEPS) &&
             (request != MOTOR_REQUEST_FOC_SPEED));

    if (request == MOTOR_REQUEST_FOC_CAL)
    {
      Motor_Fault_t fault = Motor_Protection_BoardStatus();
      uint8_t cal_result;
      float travel_deg = 0.0f;
      float align_deg = 0.0f;
      float align_span_deg = 0.0f;
      float electrical_offset_deg = 0.0f;
      float offset_range_deg = 0.0f;
      int8_t direction = 0;
      Foc_Cal_Result_t result;

      g_ol_state = 4U;
      if ((fault == MOTOR_OK) && (Current_Sense_IsAdcReady() == 0U))
      {
        fault = MOTOR_CURRENT_ADC;
      }
      if (fault != MOTOR_OK)
      {
        g_ol_state = 3U;
        Foc_Report_CalibrationBlocked(fault);
        continue;
      }

      Foc_Report_CalibrationStart();
      result = Enc_FocCommissioning_Calibrate(&travel_deg, &align_deg, &align_span_deg,
                                              &direction, &electrical_offset_deg,
                                              &offset_range_deg);
      cal_result = Current_Sense_CalibrationResult();

      // 取消或正常完成后统一按保护状态收尾；保护已退出时不得再写制动波形。
      fault = Motor_Runtime_FocTestFinish();

      if (fault != MOTOR_OK)
      {
        g_ol_faults++;
      }
      Foc_Report_CalibrationResult(result, fault, g_ol_faults, cal_result,
                                   direction, travel_deg, align_deg, align_span_deg,
                                   electrical_offset_deg, offset_range_deg);
      continue;
    }

    if (request == MOTOR_REQUEST_FOC_VERIFY)
    {
      Motor_Fault_t fault = Motor_Protection_BoardStatus();
      Encoder_FocCalibration_t calibration;
      float positive_travel_deg = 0.0f;
      float negative_travel_deg = 0.0f;
      float positive_peak_a = 0.0f;
      float negative_peak_a = 0.0f;
      Foc_Verify_Result_t result;

      g_ol_state = 4U;
      if ((fault == MOTOR_OK) && (Current_Sense_IsAdcReady() == 0U))
      {
        fault = MOTOR_CURRENT_ADC;
      }
      if (!Encoder_GetFocCalibration(&calibration))
      {
        fault = MOTOR_ZERO_FAULT;
      }
      if (fault != MOTOR_OK)
      {
        g_ol_state = 3U;
        Foc_Report_VerificationBlocked(fault);
        continue;
      }

      Foc_Report_VerificationStart(&calibration);
      result = Enc_FocCommissioning_Verify(&positive_travel_deg, &negative_travel_deg,
                                           &positive_peak_a, &negative_peak_a);

      // 低压验证与闭环试验共用同一安全收尾顺序。
      fault = Motor_Runtime_FocTestFinish();

      if (fault != MOTOR_OK)
      {
        g_ol_faults++;
      }
      Foc_Report_VerificationResult(result, fault, g_ol_faults, &calibration,
                                    positive_travel_deg, negative_travel_deg,
                                    positive_peak_a, negative_peak_a);
      continue;
    }

    if (request == MOTOR_REQUEST_FOC_CURRENT)
    {
      Motor_Fault_t fault;
      Encoder_FocCalibration_t calibration;
      Foc_Cur_Stats_t stats = {0};
      Foc_Test_Result_t result;

      fault = Motor_Runtime_FocTestPrepare(&calibration);
      if (fault != MOTOR_OK)
      {
        Foc_Report_CurrentBlocked(fault);
        continue;
      }

      Foc_Report_CurrentStart(&calibration);
      result = Foc_Diagnostics_RunCurrentTest(&stats);
      fault = Motor_Runtime_FocTestFinish();
      if (fault != MOTOR_OK)
      {
        g_ol_faults++;
      }
      Foc_Report_CurrentResult(result, fault, g_ol_faults, &calibration, &stats);
      continue;
    }

    if (request == MOTOR_REQUEST_FOC_IQ_STEPS)
    {
      Motor_Fault_t fault = Motor_Protection_BoardStatus();
      Encoder_FocCalibration_t calibration;
      Foc_Iq_Test_Stats_t stats = {0};
      Foc_Test_Result_t result;
      uint8_t selected_step = Motor_Request_GetIqStep();

      fault = Motor_Runtime_FocTestPrepare(&calibration);
      if (fault != MOTOR_OK)
      {
        Foc_Report_IqStepBlocked(fault);
        continue;
      }

      if ((selected_step < 1U) || (selected_step > FOC_IQ_STEP_COUNT))
      {
        g_ol_state = 3U;
        Dbg_Printf("FOC_IQ failed: invalid step\r\n");
        continue;
      }
      stats.step[selected_step - 1U].command_a =
          (selected_step == 1U) ? FOC_IQ_STEP_1_A :
          (selected_step == 2U) ? FOC_IQ_STEP_2_A : FOC_IQ_STEP_3_A;
      Foc_Report_IqStepStart(selected_step, &calibration, &stats);
      result = Foc_Diagnostics_RunIqStep(&stats, selected_step);
      fault = Motor_Runtime_FocTestFinish();
      if (fault != MOTOR_OK)
      {
        g_ol_faults++;
      }
      Foc_Report_IqStepResult(result, fault, g_ol_faults, selected_step,
                              &calibration, &stats);
      continue;
    }

    if (request == MOTOR_REQUEST_FOC_SPEED)
    {
      Motor_Fault_t fault = Motor_Protection_BoardStatus();
      Encoder_FocCalibration_t calibration;
      Foc_Speed_Test_Stats_t stats = {0};
      Foc_Test_Result_t result;

      fault = Motor_Runtime_FocTestPrepare(&calibration);
      if (fault != MOTOR_OK)
      {
        Foc_Report_SpeedBlocked(fault);
        continue;
      }

      Foc_Report_SpeedStart();
      result = run_foc_speed_test(&stats);
      fault = Motor_Runtime_FocTestFinish();
      if (fault != MOTOR_OK)
      {
        g_ol_faults++;
      }
      Foc_Report_SpeedResult(result, fault, g_ol_faults, &stats);
      continue;
    }

    // 按键/软件普通启动在同一电机任务上下文执行，细节封装在 V/f 模块。
    Foc_Vf_HandleStartRequest();
  }
}
