// 编码器方向/偏置标定与低电压 q 轴方向验证，只在电机任务中串行执行。
#include "Enc_FocCommissioning.h"
#include "motor_openloop.h"
#include "MT6835.h"
#include "Sense_Task.h"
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
  if (angle_deg < 0.0f) { angle_deg += 360.0f; }
  return angle_deg >= 360.0f ? 0.0f : angle_deg;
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

// 每次开始读取一个基准，随后的各个阶段共用时基及采样序号。运行期间不等串口。
typedef struct
{
  TickType_t next;
  uint32_t count;
  uint32_t resets;
  uint32_t angle21;
} Cal_Clock_t;

_Static_assert(configTICK_RATE_HZ == 1000U, "标定轨迹需要 1 ms 节拍");
_Static_assert(FOC_CAL_MEAN_MS > 0U && FOC_CAL_MEAN_MS < 2048U, "窗口整数角差和不能溢出");
_Static_assert(FOC_CAL_MULTI_POSITIONS > 0U && FOC_CAL_MULTI_POSITIONS == MOTOR_POLE_PAIRS,
               "每个极对取一个独立位置");

static Foc_Cal_Result_t abort_reason(void)
{
  return Motor_Protection_Active() ? FOC_CAL_RESULT_CANCELLED : FOC_CAL_RESULT_PROTECTION;
}

static bool cal_frame(Cal_Clock_t *clock, bool first)
{
  Encoder_Data_t enc;
  if (!Encoder_GetData(&enc) || enc.angle21 >= MT6835_ANGLE_MAX ||
      (uint32_t)(HAL_GetTick() - enc.sample_ms) > OL_ENCODER_MAX_AGE_MS ||
      (!first && (enc.sample_count == clock->count || enc.fast_resets != clock->resets)))
  {
    return false;
  }
  clock->angle21 = enc.angle21;
  clock->count = enc.sample_count;
  clock->resets = enc.fast_resets;
  return true;
}

static Foc_Cal_Result_t cal_tick(Cal_Clock_t *clock, float k, float theta)
{
  if (!Motor_Runtime_CheckAbort()) { return abort_reason(); }
  if (xTaskGetTickCount() != clock->next) { return FOC_CAL_RESULT_TIMING; }
  Motor_Pwm_Output3Phase(k, theta);
  (void)xTaskDelayUntil(&clock->next, pdMS_TO_TICKS(1U));
  if (xTaskGetTickCount() != clock->next) { return FOC_CAL_RESULT_TIMING; }
  if (!Motor_Protection_Active()) { return FOC_CAL_RESULT_PROTECTION; }
  return cal_frame(clock, false) ? FOC_CAL_RESULT_OK : FOC_CAL_RESULT_ENCODER_FAILED;
}

// 所有静止窗口都明确输出 theta=0。每个极距的旋转角在本周期内计算，避免累计相位。
static Foc_Cal_Result_t approach(Cal_Clock_t *clock, float k, bool rotate)
{
  uint32_t duration = rotate ? FOC_CAL_STEP_ROTATE_MS : FOC_CAL_VECTOR_RAMP_MS;
  for (uint32_t n = 1U; n <= duration + FOC_CAL_ALIGN_HOLD_MS; ++n)
  {
    float amplitude = k;
    float theta = 0.0f;
    if (n < duration)
    {
      float u = (float)n / (float)duration;
      if (rotate) { theta = TWO_PI_F * u - sinf(TWO_PI_F * u); }
      else { amplitude *= u; }
    }
    Foc_Cal_Result_t result = cal_tick(clock, amplitude, theta);
    if (result != FOC_CAL_RESULT_OK) { return result; }
  }
  return FOC_CAL_RESULT_OK;
}

static Foc_Cal_Result_t measure_point(Cal_Clock_t *clock, float k, int8_t direction,
                                      Foc_Cal_Point_t *point)
{
  uint32_t reference = 0U, previous_adc = 0U;
  int32_t sum = 0, minimum = 0, maximum = 0;
  float ia = 0.0f, ib = 0.0f, ic = 0.0f;
  for (uint32_t n = 0U; n < FOC_CAL_MEAN_MS; ++n)
  {
    Foc_Cal_Result_t result = cal_tick(clock, k, 0.0f);
    if (result != FOC_CAL_RESULT_OK) { return result; }
    if (n == 0U) { reference = clock->angle21; }
    // 用 21 位整数相对首帧求均值，零度附近同样有效。
    int32_t delta = MT6835_DeltaCounts(clock->angle21, reference);
    if (delta < minimum) { minimum = delta; }
    if (delta > maximum) { maximum = delta; }
    sum += delta;

    Current_Sense_Data_t adc;
    if (!Current_Sense_GetData(&adc) || (n && previous_adc == adc.sample_count))
    {
      return FOC_CAL_RESULT_PROTECTION;
    }
    previous_adc = adc.sample_count;
    ia += adc.current_a[0];
    ib += adc.current_a[1];
    ic += adc.current_a[2];
  }

  const float scale = 360.0f / (float)MT6835_ANGLE_MAX;
  point->mechanical_deg = foc_cal_wrap_deg(((float)reference + (float)sum / FOC_CAL_MEAN_MS) * scale);
  point->span_deg = (float)(maximum - minimum) * scale;
  point->offset_deg = foc_cal_wrap_deg(-(float)direction * MOTOR_POLE_PAIRS * point->mechanical_deg);
  // 同 Foc_Current.c 的幅值不变 Clarke 约定。实测电流不用于修改偏置或控制输出。
  point->alpha_a = (2.0f * ia - ib - ic) / (3.0f * FOC_CAL_MEAN_MS);
  point->beta_a = (ib - ic) * (0.57735026919f / FOC_CAL_MEAN_MS);
  if (!isfinite(point->alpha_a) || !isfinite(point->beta_a)) { return FOC_CAL_RESULT_PROTECTION; }
  return point->span_deg <= FOC_CAL_MAX_ALIGN_SPAN_DEG ? FOC_CAL_RESULT_OK : FOC_CAL_RESULT_MOVING;
}

static float circular_mean(const Foc_Cal_Point_t *points)
{
  float sine = 0.0f, cosine = 0.0f;
  for (uint32_t n = 0; n < FOC_CAL_MULTI_POSITIONS; ++n)
  {
    float phase = points[n].offset_deg * (TWO_PI_F / 360.0f);
    sine += sinf(phase);
    cosine += cosf(phase);
  }
  return foc_cal_wrap_deg(atan2f(sine, cosine) * RAD_TO_DEG_F);
}

static Foc_Cal_Result_t evaluate_points(Foc_Cal_Stats_t *s)
{
  float min_offset = 0.0f, max_offset = 0.0f;
  for (uint32_t n = 1; n < FOC_CAL_MULTI_POSITIONS; ++n)
  {
    float delta = Motor_Runtime_AngleDeltaDeg(s->point[n].offset_deg, s->point[0].offset_deg);
    min_offset = fminf(min_offset, delta);
    max_offset = fmaxf(max_offset, delta);
  }
  s->range_deg = max_offset - min_offset;
  if (s->range_deg > FOC_CAL_MAX_RANGE_DEG) { return FOC_CAL_RESULT_SPREAD; }
  s->offset_deg = circular_mean(s->point);
  s->align_deg = foc_cal_wrap_deg(-s->offset_deg * (float)s->direction / MOTOR_POLE_PAIRS);
  s->use_error_deg = Motor_Runtime_AngleDeltaDeg(s->offset_deg, ENCODER_FOC_INITIAL_OFFSET_DEG);
  if (s->direction != ENC_RPM_SIGN || fabsf(s->use_error_deg) > FOC_CAL_MAX_USE_ERROR_DEG)
  {
    return FOC_CAL_RESULT_MISMATCH;
  }
  return FOC_CAL_RESULT_OK;
}

Foc_Cal_Result_t Enc_FocCommissioning_Calibrate(Foc_Cal_Stats_t *s, bool check_first)
{
  if (s == NULL) { return FOC_CAL_RESULT_START_FAILED; }
  *s = (Foc_Cal_Stats_t){0};
  Motor_StartResult_t started = Motor_Runtime_Start();
  if (started == MOTOR_START_CANCELLED) { return FOC_CAL_RESULT_CANCELLED; }
  if (started == MOTOR_START_NOT_STILL) { return FOC_CAL_RESULT_MOVING; }
  if (started != MOTOR_START_READY) { return FOC_CAL_RESULT_START_FAILED; }

  Cal_Clock_t clock = {0};
  if (!cal_frame(&clock, true)) { return FOC_CAL_RESULT_ENCODER_FAILED; }
  s->vbus_start_v = Sense_GetVbus_V();
  s->board_start_c = Sense_GetTemp_C();
  const float k = fminf(FOC_CAL_VECTOR_V / OL_VBUS_V, MOTOR_PWM_K_MAX);
  clock.next = xTaskGetTickCount();
  Foc_Cal_Result_t result = approach(&clock, k, false);
  if (result != FOC_CAL_RESULT_OK) { return result; }

  // 方向测量使用逐帧最短差，允许一次试验超过半圈。还要检查实际行程有没有明显丢步。
  int64_t travel = 0;
  for (uint32_t n = 1; n <= FOC_CAL_DIRECTION_MS; ++n)
  {
    uint32_t previous = clock.angle21;
    float turns = (float)n * FOC_CAL_DIRECTION_HZ / 1000.0f;
    result = cal_tick(&clock, k, TWO_PI_F * (turns - floorf(turns)));
    if (result != FOC_CAL_RESULT_OK) { return result; }
    travel += MT6835_DeltaCounts(clock.angle21, previous);
  }
  s->travel_deg = (float)travel * (360.0f / (float)MT6835_ANGLE_MAX);
  const float pitch = 360.0f / MOTOR_POLE_PAIRS;
  float expected = pitch * FOC_CAL_DIRECTION_HZ * FOC_CAL_DIRECTION_MS / 1000.0f;
  if (fabsf(s->travel_deg) < FOC_CAL_MIN_TRAVEL_DEG ||
      fabsf(fabsf(s->travel_deg) - expected) > pitch * 0.5f)
  {
    return FOC_CAL_RESULT_TRAVEL;
  }
  s->direction = s->travel_deg > 0.0f ? 1 : -1;

  // 撤掉差分电压 50 ms，每拍仍响应取消、保护和断流。
  for (uint32_t n = 0; n < 50U; ++n)
  {
    result = cal_tick(&clock, 0.0f, 0.0f);
    if (result != FOC_CAL_RESULT_OK) { return result; }
  }

  const uint32_t total = FOC_CAL_MULTI_POSITIONS + (check_first ? 1U : 0U);
  for (uint32_t pos = 0; pos < total; ++pos)
  {
    result = approach(&clock, k, pos != 0U);
    if (result != FOC_CAL_RESULT_OK) { return result; }
    Foc_Cal_Point_t *point = &s->point[pos];
    result = measure_point(&clock, k, s->direction, point);
    if (result != FOC_CAL_RESULT_OK && result != FOC_CAL_RESULT_MOVING) { return result; }
    s->count++;
    s->max_span_deg = fmaxf(s->max_span_deg, point->span_deg);
    if (result != FOC_CAL_RESULT_OK) { return result; }
    if (pos != 0U)
    {
      float step = Motor_Runtime_AngleDeltaDeg(point->mechanical_deg, s->point[pos-1U].mechanical_deg);
      s->step_error_deg = step - (float)s->direction * pitch;
      if (fabsf(s->step_error_deg) > FOC_CAL_MAX_STEP_ERROR_DEG) { return FOC_CAL_RESULT_STEP; }
    }
    if (s->count == FOC_CAL_MULTI_POSITIONS)
    {
      result = evaluate_points(s);
      if (result != FOC_CAL_RESULT_OK) { return result; }
    }
  }
  if (check_first)
  {
    // 保留传统 11 点均值。另一组用回访点替代首点，不将同一位置重复加权。
    s->repeat_delta_deg = Motor_Runtime_AngleDeltaDeg(s->point[FOC_CAL_MULTI_POSITIONS].offset_deg,
                                                     s->point[0].offset_deg);
    s->matched_mean_deg = circular_mean(s->point + 1);
    if (fabsf(s->repeat_delta_deg) > FOC_CAL_MAX_RANGE_DEG) { return FOC_CAL_RESULT_SPREAD; }
  }
  s->vbus_end_v = Sense_GetVbus_V();
  s->board_end_c = Sense_GetTemp_C();
  return Motor_Runtime_CheckAbort() ? FOC_CAL_RESULT_OK : abort_reason();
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
