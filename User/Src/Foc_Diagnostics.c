// 两类历史固定电流诊断的时序与统计，仅在电机任务中串行调用。
#include "Foc_Diagnostics.h"
#include "Encoder_Task.h"
#include "Foc_Current.h"
#include "Motor_Protection.h"
#include "Motor_Pwm.h"
#include "Motor_Runtime.h"
#include "math.h"
#include "FreeRTOS.h"
#include "task.h"

// 真正的 dq 电流闭环试验。电流环在 ADC 注入完成中断里以 20 kHz 运行，
// 本函数只按 1 ms 下发平滑给定、监视与统计。先 +Id 锁住并检验 d 轴反馈，
// 再进入 +Iq。Q 阶段用编码器转速生成低幅值正向电流，测量转速越高，
// Iq 给定越低，超过目标转速后回落到 0。近期实测出现速度过冲，因此
// 本轮将目标和比例增益下调，并将 Iq 上限限制为 0.05 A。
// 这只是试验用的单向限速，不是正式速度 PI，也没有主动负 Iq 制动。
Foc_Test_Result_t Foc_Diagnostics_RunCurrentTest(Foc_Cur_Stats_t *stats)
{
  const uint32_t d_ramp_end = FOC_CUR_TEST_RAMP_MS;
  const uint32_t d_hold_end = d_ramp_end + FOC_CUR_TEST_ID_HOLD_MS;
  const uint32_t q_hold_start = d_hold_end + FOC_CUR_TEST_RAMP_MS;
  const uint32_t q_hold_end = q_hold_start + FOC_CUR_TEST_IQ_HOLD_MS;
  const uint32_t q_down_end = q_hold_end + FOC_CUR_TEST_RAMP_DOWN_MS;
  const uint32_t total_ms = q_down_end + FOC_CUR_TEST_ZERO_HOLD_MS;
  Motor_StartResult_t started;
  Foc_Test_Result_t result = FOC_TEST_RESULT_OK;
  Foc_Current_Data_t foc = {0};
  TickType_t next;
  float angle_previous = 0.0f;
  float travel = 0.0f;
  float sum_id_d = 0.0f;
  float sum_iq_d = 0.0f;
  float sum_id_q = 0.0f;
  float sum_iq_q = 0.0f;
  float sum_iq_ref_q = 0.0f;
  float max_id_err_q = 0.0f;
  float max_iq_err_q = 0.0f;
  float sum_id_err_sq_q = 0.0f;
  float sum_iq_err_sq_q = 0.0f;
  float sum_speed_q = 0.0f;
  float max_speed_q = 0.0f;
  float q_release_iq = 0.0f;
  float run_rpm = 0.0f;
  uint32_t run_elapsed = 0U;
  uint32_t samples_d = 0U;
  uint32_t samples_q = 0U;
  uint8_t have_q_angle = 0U;
  uint32_t last_count = 0xFFFFFFFFU;
  uint32_t stale_count = 0U;

  if (stats == NULL)
  {
    return FOC_TEST_RESULT_START_FAILED;
  }
  *stats = (Foc_Cur_Stats_t){0};

  started = Motor_Runtime_Start();
  if (started == MOTOR_START_CANCELLED) { return FOC_TEST_RESULT_CANCELLED; }
  if (started != MOTOR_START_READY)
  {
    return (started == MOTOR_START_BLOCKED && !Motor_Protection_Active()) ?
           FOC_TEST_RESULT_PROTECTION : FOC_TEST_RESULT_START_FAILED;
  }
  if (Foc_Current_Start(0.0f, 0.0f) == 0U)
  {
    return FOC_TEST_RESULT_START_FAILED;
  }

  next = xTaskGetTickCount();
  for (uint32_t elapsed = 0U; elapsed < total_ms; elapsed++)
  {
    float id_ref = 0.0f;
    float iq_ref = 0.0f;
    Encoder_Data_t encoder;

    if (Motor_Runtime_CheckAbort() == 0U)
    {
      result = (Motor_Protection_Active() != 0U) ?
               FOC_TEST_RESULT_CANCELLED : FOC_TEST_RESULT_PROTECTION;
      break;
    }
    if (!Encoder_GetData(&encoder) ||
        ((uint32_t)(HAL_GetTick() - encoder.sample_ms) > OL_ENCODER_MAX_AGE_MS) ||
        !isfinite(encoder.angle_raw_deg) || !isfinite(encoder.rpm_raw))
    {
      result = FOC_TEST_RESULT_ENCODER_FAILED;
      break;
    }
    run_elapsed = elapsed;
    run_rpm = encoder.rpm_raw;
    if (fabsf(encoder.rpm_raw) > FOC_CUR_TEST_MAX_RPM)
    {
      result = FOC_TEST_RESULT_OVERSPEED;
      break;
    }
    if (elapsed < d_ramp_end)
    {
      id_ref = FOC_CUR_TEST_ID_A * (float)(elapsed + 1U) / (float)FOC_CUR_TEST_RAMP_MS;
    }
    else if (elapsed < d_hold_end)
    {
      id_ref = FOC_CUR_TEST_ID_A;
    }
    else if (elapsed < q_hold_start)
    {
      float u = (float)(elapsed - d_hold_end + 1U) / (float)FOC_CUR_TEST_RAMP_MS;
      float ramp_limit = FOC_CUR_TEST_IQ_A * u;
      float governor = FOC_CUR_TEST_SPEED_KP_A_PER_RPM *
                       (FOC_CUR_TEST_SPEED_TARGET_RPM - encoder.rpm_raw);

      id_ref = FOC_CUR_TEST_ID_A * (1.0f - u);
      if (governor < 0.0f) { governor = 0.0f; }
      if (governor > ramp_limit) { governor = ramp_limit; }
      iq_ref = governor;
    }
    else if (elapsed < q_hold_end)
    {
      float governor = FOC_CUR_TEST_SPEED_KP_A_PER_RPM *
                       (FOC_CUR_TEST_SPEED_TARGET_RPM - encoder.rpm_raw);
      if (governor < 0.0f) { governor = 0.0f; }
      if (governor > FOC_CUR_TEST_IQ_A) { governor = FOC_CUR_TEST_IQ_A; }
      iq_ref = governor;
      if ((elapsed + 1U) == q_hold_end)
      {
        q_release_iq = iq_ref;
      }
    }
    else if (elapsed < q_down_end)
    {
      float u = (float)(elapsed - q_hold_end + 1U) / (float)FOC_CUR_TEST_RAMP_DOWN_MS;
      iq_ref = q_release_iq * (1.0f - u);
    }

    // 只在正 Iq 正式斜坡/保持期间检查转向。给定进入卸载斜坡后，
    // 机械回摆不应被误报成正 Iq 方向错误。
    // rpm_raw 已经在 Encoder_Task.c 中按 ENC_RPM_SIGN 做过方向统一，
    // 正向开环相序对应正值。calibration.direction 只描述机械角到电角度
    // 的换算关系，不能再次乘到 rpm_raw 上，否则 dir=-1 时会把正常正转误判成反转。
    if ((elapsed >= d_hold_end) && (elapsed < q_hold_end) &&
        (iq_ref > 0.005f) &&
        (encoder.rpm_raw < -FOC_CUR_TEST_REVERSE_RPM))
    {
      result = FOC_TEST_RESULT_WRONG_DIRECTION;
      break;
    }

    if (Foc_Current_SetReference(id_ref, iq_ref) == 0U)
    {
      result = FOC_TEST_RESULT_START_FAILED;
      break;
    }
    if (!Foc_Current_GetData(&foc))
    {
      result = FOC_TEST_RESULT_PROTECTION;
      break;
    }
    if (foc.sample_count == last_count)
    {
      stale_count++;
      if (stale_count >= 5U)
      {
        result = FOC_TEST_RESULT_ENCODER_FAILED;
        break;
      }
    }
    else
    {
      stale_count = 0U;
      last_count = foc.sample_count;
    }

    if ((elapsed >= d_ramp_end) && (elapsed < d_hold_end))
    {
      sum_id_d += foc.id;
      sum_iq_d += foc.iq;
      samples_d++;
    }
    // 从 d→q 过渡开始累计机械位移，早期保护退出时也能看到真实转动方向。
    if ((elapsed >= d_hold_end) && (elapsed < q_down_end))
    {
      float delta;

      if (have_q_angle == 0U)
      {
        angle_previous = encoder.angle_raw_deg;
        have_q_angle = 1U;
      }
      delta = Motor_Runtime_AngleDeltaDeg(encoder.angle_raw_deg, angle_previous);
      angle_previous = encoder.angle_raw_deg;
      travel += delta;
    }
    if ((elapsed >= q_hold_start) && (elapsed < q_hold_end))
    {
      float id_err = fabsf(foc.id - foc.id_ref);
      float iq_err = fabsf(foc.iq - foc.iq_ref);

      sum_id_q += foc.id;
      sum_iq_q += foc.iq;
      sum_iq_ref_q += foc.iq_ref;
      sum_id_err_sq_q += id_err * id_err;
      sum_iq_err_sq_q += iq_err * iq_err;
      sum_speed_q += encoder.rpm_raw;
      if (fabsf(encoder.rpm_raw) > max_speed_q) { max_speed_q = fabsf(encoder.rpm_raw); }
      if (id_err > max_id_err_q) { max_id_err_q = id_err; }
      if (iq_err > max_iq_err_q) { max_iq_err_q = iq_err; }
      samples_q++;
    }
    (void)xTaskDelayUntil(&next, pdMS_TO_TICKS(1U));
  }

  (void)Foc_Current_GetData(&foc);
  stats->travel_deg = travel;
  stats->peak_phase_a = foc.peak_phase_a;
  stats->exit_rpm = run_rpm;
  stats->isr_cycles_max = foc.isr_cycles_max;
  stats->saturated_cycles = foc.saturated_cycles;
  stats->id_samples = samples_d;
  stats->iq_samples = samples_q;
  stats->elapsed_ms = (result == FOC_TEST_RESULT_OK) ? total_ms : run_elapsed;
  if (samples_d > 0U)
  {
    stats->id_mean_d = sum_id_d / (float)samples_d;
    stats->iq_mean_d = sum_iq_d / (float)samples_d;
  }
  if (samples_q > 0U)
  {
    stats->id_mean_q = sum_id_q / (float)samples_q;
    stats->iq_mean_q = sum_iq_q / (float)samples_q;
    stats->iq_ref_mean_q = sum_iq_ref_q / (float)samples_q;
    stats->id_error_rms_q = sqrtf(sum_id_err_sq_q / (float)samples_q);
    stats->iq_error_rms_q = sqrtf(sum_iq_err_sq_q / (float)samples_q);
    stats->speed_mean_q = sum_speed_q / (float)samples_q;
    stats->speed_max_q = max_speed_q;
    stats->id_error_max_q = max_id_err_q;
    stats->iq_error_max_q = max_iq_err_q;
  }
  stats->exit_rpm = run_rpm;

  // 先撤销中断侧的接管，再写三低侧零占空比。之后由任务外层完成 100 ms 制动。
  Foc_Current_Stop();
  Motor_Pwm_WriteCompare(0U, 0U, 0U);
  return result;
}

// 固定 Iq 单档试验。先以 Id 建立坐标，再将 Id 交叉降到零并施加有限时长的
// 正 Iq。每次命令只测试一个档位，测试结束后停机，避免空载速度跨档累积。
Foc_Test_Result_t Foc_Diagnostics_RunIqStep(Foc_Iq_Test_Stats_t *stats,
                                            uint8_t selected_step)
{
  const float iq_command[FOC_IQ_STEP_COUNT] =
  {
    FOC_IQ_STEP_1_A, FOC_IQ_STEP_2_A, FOC_IQ_STEP_3_A
  };
  const uint32_t id_ramp_end = FOC_IQ_STEP_ID_RAMP_MS;
  const uint32_t id_hold_end = id_ramp_end + FOC_IQ_STEP_ID_HOLD_MS;
  const uint32_t selected_index = (uint32_t)selected_step - 1U;
  // 仅 0.08 A 档缩短脉冲，避免空载转子在完整 40 ms 保持前越过 60 rpm。
  const uint32_t iq_ramp_ms = (selected_index == 2U) ?
                              FOC_IQ_STEP_3_RAMP_MS : FOC_IQ_STEP_RAMP_MS;
  const uint32_t iq_hold_ms = (selected_index == 2U) ?
                              FOC_IQ_STEP_3_HOLD_MS : FOC_IQ_STEP_HOLD_MS;
  const uint32_t iq_down_ms = (selected_index == 2U) ?
                              FOC_IQ_STEP_3_DOWN_MS : FOC_IQ_STEP_DOWN_MS;
  const uint32_t step_period = iq_ramp_ms + iq_hold_ms +
                               iq_down_ms + FOC_IQ_STEP_GAP_MS;
  const uint32_t steps_end = id_hold_end + step_period;
  const uint32_t total_ms = steps_end + FOC_IQ_STEP_ZERO_HOLD_MS;
  Motor_StartResult_t started;
  Foc_Test_Result_t result = FOC_TEST_RESULT_OK;
  Foc_Current_Data_t foc = {0};
  TickType_t next;
  float angle_previous = 0.0f;
  uint8_t have_step_angle = 0U;
  uint32_t last_count = 0xFFFFFFFFU;
  uint32_t stale_count = 0U;
  uint32_t run_elapsed = 0U;
  float run_rpm = 0.0f;
  float sum_id = 0.0f;
  float sum_iq = 0.0f;
  float sum_id_error_sq = 0.0f;
  float sum_iq_error_sq = 0.0f;
  uint32_t id_samples = 0U;
  uint32_t active_step = FOC_IQ_STEP_COUNT;
  uint32_t step_sat_start = 0U;

  if ((stats == NULL) || (selected_step < 1U) ||
      (selected_step > FOC_IQ_STEP_COUNT))
  {
    return FOC_TEST_RESULT_START_FAILED;
  }
  *stats = (Foc_Iq_Test_Stats_t){0};
  stats->step[selected_index].command_a = iq_command[selected_index];

  started = Motor_Runtime_Start();
  if (started == MOTOR_START_CANCELLED) { return FOC_TEST_RESULT_CANCELLED; }
  if (started != MOTOR_START_READY)
  {
    return (started == MOTOR_START_BLOCKED && !Motor_Protection_Active()) ?
           FOC_TEST_RESULT_PROTECTION : FOC_TEST_RESULT_START_FAILED;
  }
  if (Foc_Current_Start(0.0f, 0.0f) == 0U) { return FOC_TEST_RESULT_START_FAILED; }

  next = xTaskGetTickCount();
  for (uint32_t elapsed = 0U; elapsed < total_ms; elapsed++)
  {
    float id_ref = 0.0f;
    float iq_ref = 0.0f;
    uint32_t step_index = FOC_IQ_STEP_COUNT;
    uint32_t step_start = 0U;
    uint32_t step_hold_start = 0U;
    uint32_t step_down_start = 0U;
    uint32_t step_end = 0U;
    Encoder_Data_t encoder;

    if (Motor_Runtime_CheckAbort() == 0U)
    {
      result = (Motor_Protection_Active() != 0U) ?
               FOC_TEST_RESULT_CANCELLED : FOC_TEST_RESULT_PROTECTION;
      break;
    }
    if (!Encoder_GetData(&encoder) ||
        ((uint32_t)(HAL_GetTick() - encoder.sample_ms) > OL_ENCODER_MAX_AGE_MS) ||
        !isfinite(encoder.angle_raw_deg) || !isfinite(encoder.rpm_raw))
    {
      result = FOC_TEST_RESULT_ENCODER_FAILED;
      break;
    }
    run_elapsed = elapsed;
    run_rpm = encoder.rpm_raw;
    if (fabsf(encoder.rpm_raw) > FOC_IQ_STEP_MAX_RPM)
    {
      result = FOC_TEST_RESULT_OVERSPEED;
      break;
    }
    // 方向由完整时序后的净机械位移判定，不用瞬时 rpm_raw 提前中止。
    // 低电流时齿槽、静摩擦以及释放 +Id 后的回摆都可能产生短暂负速度，
    // 它不等于正 Iq 的稳态转矩方向错误；绝对转速超限保护仍然全程有效。

    if (elapsed < id_ramp_end)
    {
      id_ref = FOC_IQ_STEP_ID_A * (float)(elapsed + 1U) / (float)FOC_IQ_STEP_ID_RAMP_MS;
    }
    else if (elapsed < id_hold_end)
    {
      id_ref = FOC_IQ_STEP_ID_A;
    }
    else if (elapsed < (id_hold_end + step_period))
    {
      step_index = selected_index;
      step_start = id_hold_end;
      step_hold_start = step_start + iq_ramp_ms;
      step_down_start = step_hold_start + iq_hold_ms;
      step_end = step_down_start + iq_down_ms;
      {
        uint32_t step_elapsed = elapsed - step_start;
        // 每次命令只执行一个档位，因此选定档位开始时都必须用同一斜坡
        // 将 +Id 交叉降至零，不能只在 0.03 A 档处理而让其余档位阶跃撤销。
        if (step_elapsed < iq_ramp_ms)
        {
          float u = (float)(step_elapsed + 1U) / (float)iq_ramp_ms;
          id_ref = FOC_IQ_STEP_ID_A * (1.0f - u);
          iq_ref = iq_command[step_index] * u;
        }
        else if (step_elapsed < (iq_ramp_ms + iq_hold_ms))
        {
          iq_ref = iq_command[step_index];
        }
        else if (step_elapsed < (iq_ramp_ms + iq_hold_ms + iq_down_ms))
        {
          float u = (float)(step_elapsed - iq_ramp_ms -
                            iq_hold_ms + 1U) / (float)iq_down_ms;
          iq_ref = iq_command[step_index] * (1.0f - u);
        }
      }
    }

    if (Foc_Current_SetReference(id_ref, iq_ref) == 0U)
    {
      result = FOC_TEST_RESULT_START_FAILED;
      break;
    }
    if (!Foc_Current_GetData(&foc))
    {
      result = FOC_TEST_RESULT_PROTECTION;
      break;
    }
    if (foc.sample_count == last_count)
    {
      stale_count++;
      if (stale_count >= 5U)
      {
        result = FOC_TEST_RESULT_ENCODER_FAILED;
        break;
      }
    }
    else
    {
      stale_count = 0U;
      last_count = foc.sample_count;
    }

    if ((elapsed >= id_ramp_end) && (elapsed < id_hold_end))
    {
      float id_error = foc.id - FOC_IQ_STEP_ID_A;
      float iq_error = foc.iq;

      sum_id += foc.id;
      sum_iq += foc.iq;
      sum_id_error_sq += id_error * id_error;
      sum_iq_error_sq += iq_error * iq_error;
      id_samples++;
    }

    if (step_index < FOC_IQ_STEP_COUNT)
    {
      Foc_Iq_Step_Stats_t *step = &stats->step[step_index];

      if (active_step != step_index)
      {
        active_step = step_index;
        step_sat_start = foc.saturated_cycles;
        angle_previous = encoder.angle_raw_deg;
        have_step_angle = 1U;
      }
      if ((have_step_angle != 0U) && (elapsed < step_end))
      {
        step->travel_deg += Motor_Runtime_AngleDeltaDeg(encoder.angle_raw_deg, angle_previous);
        angle_previous = encoder.angle_raw_deg;
      }
      if ((elapsed >= step_hold_start) && (elapsed < step_down_start))
      {
        float id_error = foc.id - foc.id_ref;
        float iq_error = foc.iq - foc.iq_ref;

        step->id_mean_a += foc.id;
        step->iq_mean_a += foc.iq;
        step->id_error_rms_a += id_error * id_error;
        step->iq_error_rms_a += iq_error * iq_error;
        step->speed_mean_rpm += encoder.rpm_raw;
        if (fabsf(encoder.rpm_raw) > step->speed_max_rpm)
        {
          step->speed_max_rpm = fabsf(encoder.rpm_raw);
        }
        step->samples++;
      }
      if (elapsed + 1U == step_end)
      {
        step->saturated_cycles = foc.saturated_cycles - step_sat_start;
        have_step_angle = 0U;
      }
    }
    (void)xTaskDelayUntil(&next, pdMS_TO_TICKS(1U));
  }

  (void)Foc_Current_GetData(&foc);
  stats->peak_phase_a = foc.peak_phase_a;
  stats->isr_cycles_max = foc.isr_cycles_max;
  stats->saturated_cycles = foc.saturated_cycles;
  stats->elapsed_ms = (result == FOC_TEST_RESULT_OK) ? total_ms : run_elapsed;
  stats->id_samples = id_samples;
  if (id_samples > 0U)
  {
    float count = (float)id_samples;
    stats->id_mean_a = sum_id / (float)id_samples;
    stats->iq_mean_a = sum_iq / (float)id_samples;
    stats->id_error_rms_a = sqrtf(sum_id_error_sq / count);
    stats->iq_error_rms_a = sqrtf(sum_iq_error_sq / count);
  }
  for (uint32_t i = 0U; i < FOC_IQ_STEP_COUNT; i++)
  {
    Foc_Iq_Step_Stats_t *step = &stats->step[i];
    if (step->samples > 0U)
    {
      float count = (float)step->samples;
      step->id_mean_a /= count;
      step->iq_mean_a /= count;
      step->id_error_rms_a = sqrtf(step->id_error_rms_a / count);
      step->iq_error_rms_a = sqrtf(step->iq_error_rms_a / count);
      step->speed_mean_rpm /= count;
    }
  }
  stats->exit_rpm = run_rpm;
  Foc_Current_Stop();
  Motor_Pwm_WriteCompare(0U, 0U, 0U);
  return result;
}
