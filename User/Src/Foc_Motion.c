// 正反向共用同一条梯形速度轨迹，零速段继续闭环。此模块不读硬件，不改变 PI 状态。
#include "Foc_Motion.h"
#include <math.h>

#define MOTION_OPPOSITE_MS   20U
#define MOTION_OPPOSITE_RPM   2.0f
#define MOTION_CHECK_MS     200U
#define MOTION_MIN_RATIO      0.25f

_Static_assert(FOC_MOTION_SETTLE_MS > 0U && FOC_MOTION_SETTLE_MS <= FOC_MOTION_ZERO_MS,
               "零速判别窗口必须在零速段内");
_Static_assert(FOC_SPEED_TEST_HOLD_MS >= MOTION_CHECK_MS, "恒速段过短，无法检查方向与起转");

float Foc_Motion_Target(uint32_t elapsed, float amplitude_rpm)
{
  if (elapsed >= FOC_MOTION_ACTIVE_MS) { return 0.0f; }
  uint32_t step = elapsed % FOC_MOTION_LEG_MS + 1U;
  float target = elapsed < FOC_MOTION_LEG_MS ? amplitude_rpm : -amplitude_rpm;
  if (step <= FOC_SPEED_TEST_RAMP_MS)
  {
    return target * ((float)step / (float)FOC_SPEED_TEST_RAMP_MS);
  }
  if (step <= FOC_SPEED_TEST_ACTIVE_MS) { return target; }
  step -= FOC_SPEED_TEST_ACTIVE_MS;
  if (step < FOC_SPEED_TEST_RAMP_MS)
  {
    return target * ((float)(FOC_SPEED_TEST_RAMP_MS - step) / (float)FOC_SPEED_TEST_RAMP_MS);
  }
  return 0.0f;
}

Foc_Test_Result_t Foc_Motion_Observe(Foc_Motion_State_t *state, Foc_Speed_Test_Stats_t *s,
                                     uint32_t elapsed, int32_t directed_delta,
                                     const Foc_Speed_Data_t *v)
{
  const uint32_t t = elapsed % FOC_MOTION_LEG_MS;
  const bool reverse = elapsed >= FOC_MOTION_LEG_MS;
  const bool cruise = t >= FOC_SPEED_TEST_RAMP_MS && t < FOC_SPEED_TEST_ACTIVE_MS;
  const bool zero = t >= FOC_MOTION_LEG_MS - FOC_MOTION_ZERO_MS;
  const float directed = reverse ? -v->feedback_rpm : v->feedback_rpm;

  // 饱和计时跨越阶段。允许换向起步时有短暂滞后，明显反向则提前退出。
  state->limited_ms = fabsf(v->iq_ref_a) >= FOC_SPEED_IQ_LIMIT_A ? state->limited_ms + 1U : 0U;
  state->opposite_ms = (!zero && directed < -MOTION_OPPOSITE_RPM) ? state->opposite_ms + 1U : 0U;
  if (state->limited_ms >= FOC_MOTION_LIMIT_MS) { return FOC_TEST_RESULT_IQ_LIMIT; }
  if (state->opposite_ms >= MOTION_OPPOSITE_MS) { return FOC_TEST_RESULT_WRONG_DIRECTION; }
  if (cruise || zero)
  {
    Foc_Motion_Segment_t *part = &s->segment[(reverse ? 2U : 0U) + (zero ? 1U : 0U)];
    part->samples++;
    part->sum_rpm += v->feedback_rpm;
    part->sum_error_sq += v->error_rpm * v->error_rpm;
    part->sum_ref_a += v->iq_ref_a;
    part->travel_counts += directed_delta;
    if (zero && t >= FOC_MOTION_LEG_MS - FOC_MOTION_SETTLE_MS)
    {
      part->tail_abs_sum_rpm += fabsf(v->feedback_rpm);
    }
    if (cruise && part->samples == MOTION_CHECK_MS &&
        (reverse ? -part->sum_rpm : part->sum_rpm) < s->target_rpm * MOTION_MIN_RATIO * MOTION_CHECK_MS)
    {
      return FOC_TEST_RESULT_LOW_MOTION;
    }
  }
  return FOC_TEST_RESULT_OK;
}

bool Foc_Motion_Settled(const Foc_Speed_Test_Stats_t *s, uint32_t elapsed,
                        float rpm, float raw_rpm)
{
  const Foc_Motion_Segment_t *zero = &s->segment[elapsed == FOC_MOTION_LEG_MS ? 1U : 3U];
  // 对绝对值取均值，避免来回振荡时正负相抵。
  return zero->samples == FOC_MOTION_ZERO_MS &&
         zero->tail_abs_sum_rpm <= FOC_MOTION_SETTLE_RPM * FOC_MOTION_SETTLE_MS &&
         fabsf(rpm) <= FOC_MOTION_SETTLE_RPM && fabsf(raw_rpm) <= FOC_MOTION_SETTLE_RPM;
}
