// 编码器方向/偏置标定与低电压 q 轴方向验证，只在电机任务中串行执行。
#include "Enc_FocCommissioning.h"
#include "motor_openloop.h"
#include "DeBug_Uart.h"
#include "Current_Sense.h"
#include "Encoder_Task.h"
#include "Motor_Protection.h"
#include "Motor_Pwm.h"
#include "Motor_Runtime.h"
#include "Motor_Math.h"
#include "stm32g4xx_hal.h"
#include "math.h"
#include "FreeRTOS.h"
#include "task.h"

/* 把角度限制到 [0, 360) 度。标定过程使用原始角度，不能使用显示滤波角。 */
static float foc_cal_wrap_deg(float angle_deg)
{
  angle_deg = fmodf(angle_deg, 360.0f);
  if (angle_deg < 0.0f)
  {
    angle_deg += 360.0f;
  }
  return angle_deg;
}

static uint8_t foc_cal_read_angle(float *angle_deg)
{
  Encoder_Data_t data;

  if ((angle_deg == NULL) || !Encoder_GetData(&data) ||
      !isfinite(data.angle_raw_deg) ||
      (data.angle_raw_deg < 0.0f) || (data.angle_raw_deg >= 360.0f) ||
      ((uint32_t)(HAL_GetTick() - data.sample_ms) > OL_ENCODER_MAX_AGE_MS))
  {
    return 0U;
  }

  *angle_deg = data.angle_raw_deg;
  return 1U;
}

/* 以 theta_e=0 的固定电角度矢量吸住转子。先缓慢增加电压，降低突然
 * 施加磁场造成的机械冲击，再保持一段时间让转子稳定。 */
static uint8_t foc_cal_align_vector(TickType_t *next)
{
  const float k_max = (FOC_CAL_VECTOR_V / OL_VBUS_V < MOTOR_PWM_K_MAX) ?
                      (FOC_CAL_VECTOR_V / OL_VBUS_V) : MOTOR_PWM_K_MAX;
  const uint32_t total_ms = FOC_CAL_VECTOR_RAMP_MS + FOC_CAL_ALIGN_HOLD_MS;

  if (next == NULL)
  {
    return 0U;
  }

  for (uint32_t elapsed = 0U; elapsed < total_ms; elapsed++)
  {
    float ramp = 1.0f;

    if (Motor_Runtime_CheckAbort() == 0U)
    {
      return 0U;
    }
    if (elapsed < FOC_CAL_VECTOR_RAMP_MS)
    {
      ramp = (float)(elapsed + 1U) / (float)FOC_CAL_VECTOR_RAMP_MS;
    }
    Motor_Pwm_Output3Phase(k_max * ramp, 0.0f);
    (void)xTaskDelayUntil(next, pdMS_TO_TICKS(1U));
  }
  return 1U;
}

// 保持电压矢量幅值不变，用余弦平滑的速度曲线转过一个电周期。
// 起止速度均为零，避免突然启停让转子冲过相邻的机械稳定点。
// 随后保持目标矢量，让转子在新稳定点停稳。target_position 从 1 开始。
static uint8_t foc_cal_rotate_pitch(float k, uint32_t target_position, TickType_t *next)
{
  const uint32_t rotate_ms = FOC_CAL_STEP_ROTATE_MS;
  float theta;

  if ((next == NULL) || (k <= 0.0f) || (target_position == 0U))
  {
    return 0U;
  }

  for (uint32_t elapsed = 0U; elapsed < rotate_ms; elapsed++)
  {
    float u;
    float progress;

    if (Motor_Runtime_CheckAbort() == 0U)
    {
      return 0U;
    }
    u = (float)(elapsed + 1U) / (float)rotate_ms;
    // progress=u-sin(2*pi*u)/(2*pi) 从 0 平滑到 1，端点速度为 0。
    progress = u - sinf(TWO_PI_F * u) / TWO_PI_F;
    theta = TWO_PI_F * ((float)(target_position - 1U) + progress);
    Motor_Pwm_Output3Phase(k, theta);
    (void)xTaskDelayUntil(next, pdMS_TO_TICKS(1U));
  }

  // 新稳定点与旧稳定点相差一个机械极距，电角度指向同一方向。
  theta = TWO_PI_F * (float)target_position;
  for (uint32_t elapsed = 0U; elapsed < FOC_CAL_ALIGN_HOLD_MS; elapsed++)
  {
    if (Motor_Runtime_CheckAbort() == 0U)
    {
      return 0U;
    }
    Motor_Pwm_Output3Phase(k, theta);
    (void)xTaskDelayUntil(next, pdMS_TO_TICKS(1U));
  }
  return 1U;
}

// 执行一次方向辨识和多位置电角度零点标定。
// 1. 固定矢量吸住转子，再以 2 Hz 旋转 3 s，由编码器机械角增量确定方向。
// 2. 吸回零矢量后，记录当前机械稳定点；随后每个电周期把矢量平滑转过
//    一个机械极距，依次在 11 个机械稳定点静止采样，不依赖转子停在哪个极对。
// 3. 每个稳定点求一个机械角均值及偏置，最后对 MOTOR_POLE_PAIRS 个偏置做圆周平均。
// 4. 返回的 electrical_offset_deg 是诊断量 offset_meas，不是控制直接使用的偏置。
// Encoder_SetFocCalibration 保存实测值供比较，但实际电角度仍用确认后的固定偏置。
Foc_Cal_Result_t Enc_FocCommissioning_Calibrate(float *travel_deg, float *align_deg,
                                            float *align_span_deg, int8_t *direction,
                                            float *electrical_offset_deg,
                                            float *offset_range_deg)
{
  Motor_StartResult_t started;
  TickType_t next;
  float previous_angle;
  float current_angle;
  float travel = 0.0f;
  float k_direction;
  float k_align;
  float theta = 0.0f;
  float previous_align = 0.0f;
  float first_offset = 0.0f;
  float min_offset_delta = 0.0f;
  float max_offset_delta = 0.0f;
  float sum_offset_sin = 0.0f;
  float sum_offset_cos = 0.0f;
  float max_span = 0.0f;

  if ((travel_deg == NULL) || (align_deg == NULL) || (align_span_deg == NULL) ||
      (direction == NULL) || (electrical_offset_deg == NULL) ||
      (offset_range_deg == NULL))
  {
    return FOC_CAL_RESULT_START_FAILED;
  }

  *travel_deg = 0.0f;
  *align_deg = 0.0f;
  *align_span_deg = 0.0f;
  *direction = 0;
  *electrical_offset_deg = 0.0f;
  *offset_range_deg = 0.0f;

  started = Motor_Runtime_Start();
  if (started == MOTOR_START_CANCELLED)
  {
    return FOC_CAL_RESULT_CANCELLED;
  }
  if (started == MOTOR_START_NOT_STILL)
  {
    return FOC_CAL_RESULT_MOVING;
  }
  if (started != MOTOR_START_READY)
  {
    return FOC_CAL_RESULT_START_FAILED;
  }

  next = xTaskGetTickCount();
  if (foc_cal_align_vector(&next) == 0U)
  {
    return (Motor_Protection_Active() != 0U) ?
           FOC_CAL_RESULT_CANCELLED : FOC_CAL_RESULT_PROTECTION;
  }
  if (foc_cal_read_angle(&previous_angle) == 0U)
  {
    return FOC_CAL_RESULT_ENCODER_FAILED;
  }

  k_direction = (FOC_CAL_VECTOR_V / OL_VBUS_V < MOTOR_PWM_K_MAX) ?
                (FOC_CAL_VECTOR_V / OL_VBUS_V) : MOTOR_PWM_K_MAX;
  for (uint32_t elapsed = 0U; elapsed < FOC_CAL_DIRECTION_MS; elapsed++)
  {
    if (Motor_Runtime_CheckAbort() == 0U)
    {
      return (Motor_Protection_Active() != 0U) ?
             FOC_CAL_RESULT_CANCELLED : FOC_CAL_RESULT_PROTECTION;
    }

    theta += TWO_PI_F * FOC_CAL_DIRECTION_HZ * 0.001f;
    if (theta >= TWO_PI_F)
    {
      theta -= TWO_PI_F;
    }
    Motor_Pwm_Output3Phase(k_direction, theta);
    (void)xTaskDelayUntil(&next, pdMS_TO_TICKS(1U));

    if (foc_cal_read_angle(&current_angle) == 0U)
    {
      return FOC_CAL_RESULT_ENCODER_FAILED;
    }
    travel += Motor_Runtime_AngleDeltaDeg(current_angle, previous_angle);
    previous_angle = current_angle;
  }

  *travel_deg = travel;
  if (fabsf(travel) < FOC_CAL_MIN_TRAVEL_DEG)
  {
    return FOC_CAL_RESULT_ENCODER_FAILED;
  }
  *direction = (travel > 0.0f) ? 1 : -1;

  /* 先撤掉差分电压，让转子从旋转状态过渡到新的固定矢量，随后重新
   * 逐渐加压。这样得到的平均机械角不混入突变过程中的明显摆动。 */
  Motor_Pwm_Output3Phase(0.0f, 0.0f);
  vTaskDelay(pdMS_TO_TICKS(50U));
  next = xTaskGetTickCount();
  if (foc_cal_align_vector(&next) == 0U)
  {
    return (Motor_Protection_Active() != 0U) ?
           FOC_CAL_RESULT_CANCELLED : FOC_CAL_RESULT_PROTECTION;
  }

  k_align = (FOC_CAL_VECTOR_V / OL_VBUS_V < MOTOR_PWM_K_MAX) ?
            (FOC_CAL_VECTOR_V / OL_VBUS_V) : MOTOR_PWM_K_MAX;
  for (uint32_t position = 0U; position < FOC_CAL_MULTI_POSITIONS; position++)
  {
    float reference = 0.0f;
    float sum_delta = 0.0f;
    float min_delta = 0.0f;
    float max_delta = 0.0f;
    float align_at_position;
    float offset_at_position;
    float offset_delta;
    uint32_t sample_count = 0U;

    if (position > 0U)
    {
      next = xTaskGetTickCount();
      if (foc_cal_rotate_pitch(k_align, position, &next) == 0U)
      {
        return (Motor_Protection_Active() != 0U) ?
               FOC_CAL_RESULT_CANCELLED : FOC_CAL_RESULT_PROTECTION;
      }
    }

    theta = TWO_PI_F * (float)position;
    next = xTaskGetTickCount();
    for (uint32_t elapsed = 0U; elapsed < FOC_CAL_MEAN_MS; elapsed++)
    {
      float delta;

      if (Motor_Runtime_CheckAbort() == 0U)
      {
        return (Motor_Protection_Active() != 0U) ?
               FOC_CAL_RESULT_CANCELLED : FOC_CAL_RESULT_PROTECTION;
      }
      Motor_Pwm_Output3Phase(k_align, theta);
      (void)xTaskDelayUntil(&next, pdMS_TO_TICKS(1U));
      if (foc_cal_read_angle(&current_angle) == 0U)
      {
        return FOC_CAL_RESULT_ENCODER_FAILED;
      }

      if (sample_count == 0U)
      {
        reference = current_angle;
        min_delta = 0.0f;
        max_delta = 0.0f;
      }
      delta = Motor_Runtime_AngleDeltaDeg(current_angle, reference);
      if (delta < min_delta) { min_delta = delta; }
      if (delta > max_delta) { max_delta = delta; }
      sum_delta += delta;
      sample_count++;
    }

    if (sample_count == 0U)
    {
      return FOC_CAL_RESULT_ENCODER_FAILED;
    }
    align_at_position = foc_cal_wrap_deg(reference + (sum_delta / (float)sample_count));
    if ((max_delta - min_delta) > max_span)
    {
      max_span = max_delta - min_delta;
    }
    if ((max_delta - min_delta) > FOC_CAL_MAX_ALIGN_SPAN_DEG)
    {
      return FOC_CAL_RESULT_MOVING;
    }

    offset_at_position = foc_cal_wrap_deg(-((float)(*direction) *
                                             (float)MOTOR_POLE_PAIRS *
                                             align_at_position));
    Dbg_Printf("ENC_FOC sample %lu/%u align=%s deg span=%s deg offset=%s deg\r\n",
               (unsigned long)(position + 1U), (unsigned)FOC_CAL_MULTI_POSITIONS,
               Dbg_FmtX2(align_at_position), Dbg_FmtX2(max_delta - min_delta),
               Dbg_FmtX2(offset_at_position));

    if (position == 0U)
    {
      first_offset = offset_at_position;
    }
    else
    {
      // 转过一个电周期后应停在相邻极对；增量异常说明丢步或未可靠吸合。
      float expected_step = (float)(*direction) *
                            (360.0f / (float)MOTOR_POLE_PAIRS);
      float step_delta = Motor_Runtime_AngleDeltaDeg(align_at_position, previous_align);
      if (fabsf(step_delta - expected_step) > FOC_CAL_MAX_STEP_ERROR_DEG)
      {
        Dbg_Printf("ENC_FOC step mismatch: got=%s deg expected=%s deg\r\n",
                   Dbg_FmtX2(step_delta), Dbg_FmtX2(expected_step));
        return FOC_CAL_RESULT_ENCODER_FAILED;
      }
    }
    previous_align = align_at_position;

    offset_delta = Motor_Runtime_AngleDeltaDeg(offset_at_position, first_offset);
    if (offset_delta < min_offset_delta) { min_offset_delta = offset_delta; }
    if (offset_delta > max_offset_delta) { max_offset_delta = offset_delta; }
    sum_offset_sin += sinf(offset_at_position * (TWO_PI_F / 360.0f));
    sum_offset_cos += cosf(offset_at_position * (TWO_PI_F / 360.0f));
  }

  // 偏置可能跨过 0/360 度，圆周平均避免算术平均在边界处出错。
  *electrical_offset_deg = foc_cal_wrap_deg(atan2f(sum_offset_sin, sum_offset_cos) *
                                             RAD_TO_DEG_F);
  *offset_range_deg = max_offset_delta - min_offset_delta;
  *align_span_deg = max_span;
  // align_deg 改为与平均偏置等效的机械角，使日志仍满足同一个角度关系式。
  *align_deg = foc_cal_wrap_deg(-(*electrical_offset_deg) * (float)(*direction) /
                                (float)MOTOR_POLE_PAIRS);
  Encoder_SetFocCalibration(*direction, *electrical_offset_deg, *align_deg);
  return FOC_CAL_RESULT_OK;
}

/* 用当前编码器电角度生成低幅值 q 轴电压矢量。该阶段没有电流 PI，
 * 相电流只作在线监视，超过保守阈值就退出，不能把它当作恒流 Iq 测试。 */
static Foc_Verify_Result_t run_foc_q_segment(int8_t q_sign, float *travel_deg,
                                             float *peak_current_a)
{
  TickType_t next = xTaskGetTickCount();
  float previous_angle;
  float travel = 0.0f;
  float peak = 0.0f;

  if ((travel_deg == NULL) || (peak_current_a == NULL) ||
      ((q_sign != 1) && (q_sign != -1)) ||
      (foc_cal_read_angle(&previous_angle) == 0U))
  {
    return FOC_VERIFY_RESULT_ENCODER_FAILED;
  }
  *travel_deg = 0.0f;
  *peak_current_a = 0.0f;

  for (uint32_t elapsed = 0U; elapsed < FOC_VERIFY_Q_HOLD_MS; elapsed++)
  {
    Encoder_Data_t encoder;
    Current_Sense_Data_t current;
    float electrical_deg;
    float theta;
    float amplitude;

    if (Motor_Runtime_CheckAbort() == 0U)
    {
      return (Motor_Protection_Active() != 0U) ?
             FOC_VERIFY_RESULT_CANCELLED : FOC_VERIFY_RESULT_PROTECTION;
    }
    if (!Encoder_GetData(&encoder) ||
        ((uint32_t)(HAL_GetTick() - encoder.sample_ms) > OL_ENCODER_MAX_AGE_MS) ||
        !isfinite(encoder.angle_raw_deg) || !isfinite(encoder.rpm_raw))
    {
      return FOC_VERIFY_RESULT_ENCODER_FAILED;
    }
    if (!Current_Sense_GetData(&current))
    {
      return FOC_VERIFY_RESULT_PROTECTION;
    }
    if (fabsf(encoder.rpm_raw) > FOC_VERIFY_MAX_RPM)
    {
      return FOC_VERIFY_RESULT_OVERSPEED;
    }

    for (uint32_t phase = 0U; phase < CURRENT_SENSE_PHASES; phase++)
    {
      float magnitude = fabsf(current.current_a[phase]);
      if (magnitude > peak) { peak = magnitude; }
      if (magnitude > FOC_VERIFY_CURRENT_LIMIT_A)
      {
        *travel_deg = travel;
        *peak_current_a = peak;
        return FOC_VERIFY_RESULT_CURRENT_LIMIT;
      }
    }

    electrical_deg = Encoder_GetElectricalAngleDeg(encoder.angle_raw_deg);
    if (!isfinite(electrical_deg))
    {
      return FOC_VERIFY_RESULT_ENCODER_FAILED;
    }
    travel += Motor_Runtime_AngleDeltaDeg(encoder.angle_raw_deg, previous_angle);
    previous_angle = encoder.angle_raw_deg;

    amplitude = FOC_VERIFY_Q_V;
    if (elapsed < FOC_VERIFY_Q_RAMP_MS)
    {
      amplitude *= (float)(elapsed + 1U) / (float)FOC_VERIFY_Q_RAMP_MS;
    }
    // 三相电压定义采用 alpha=cos(theta)、beta=sin(theta)，所以 +Vq 对应
    // 电角度 +90 度，-Vq 对应 -90 度。方向变化由编码器角反馈持续跟踪。
    theta = (electrical_deg + (float)q_sign * 90.0f) *
            (TWO_PI_F / 360.0f);
    Motor_Pwm_Output3Phase(amplitude / OL_VBUS_V, theta);
    (void)xTaskDelayUntil(&next, pdMS_TO_TICKS(1U));
  }

  *travel_deg = travel;
  *peak_current_a = peak;
  return FOC_VERIFY_RESULT_OK;
}

/* 先运行 +Vq，再短接制动静置 100 ms，最后运行 -Vq。
 * 正负段的编码器机械位移应分别对应已标定 direction 的正负方向。 */
Foc_Verify_Result_t Enc_FocCommissioning_Verify(float *positive_travel_deg,
                                                float *negative_travel_deg,
                                                float *positive_peak_a,
                                                float *negative_peak_a)
{
  Motor_StartResult_t started;
  Foc_Verify_Result_t result;
  TickType_t next;

  if ((positive_travel_deg == NULL) || (negative_travel_deg == NULL) ||
      (positive_peak_a == NULL) || (negative_peak_a == NULL))
  {
    return FOC_VERIFY_RESULT_START_FAILED;
  }
  *positive_travel_deg = 0.0f;
  *negative_travel_deg = 0.0f;
  *positive_peak_a = 0.0f;
  *negative_peak_a = 0.0f;

  started = Motor_Runtime_Start();
  if (started == MOTOR_START_CANCELLED) { return FOC_VERIFY_RESULT_CANCELLED; }
  if (started != MOTOR_START_READY)
  {
    return (started == MOTOR_START_BLOCKED && !Motor_Protection_Active()) ?
           FOC_VERIFY_RESULT_PROTECTION : FOC_VERIFY_RESULT_START_FAILED;
  }

  result = run_foc_q_segment(1, positive_travel_deg, positive_peak_a);
  if (result != FOC_VERIFY_RESULT_OK)
  {
    return result;
  }

  // 三低侧短接制动让正向试验的残余转速先衰减，避免立即反向施加 q 轴电压。
  Motor_Pwm_WriteCompare(0U, 0U, 0U);
  next = xTaskGetTickCount();
  for (uint32_t elapsed = 0U; elapsed < FOC_VERIFY_NEUTRAL_MS; elapsed++)
  {
    if (Motor_Runtime_CheckAbort() == 0U)
    {
      return (Motor_Protection_Active() != 0U) ?
             FOC_VERIFY_RESULT_CANCELLED : FOC_VERIFY_RESULT_PROTECTION;
    }
    (void)xTaskDelayUntil(&next, pdMS_TO_TICKS(1U));
  }

  return run_foc_q_segment(-1, negative_travel_deg, negative_peak_a);
}
