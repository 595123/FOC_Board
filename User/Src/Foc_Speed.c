// 1 kHz 速度 PI 外环，积分步长与编码器测速使用同一时间基准。
#include "Foc_Speed.h"
#include "Pid.h"
#include "Signal_filter.h"
#include <math.h>

_Static_assert((MOTOR_TORQUE_CONSTANT_NM_PER_A > 0.0f) &&
               (MOTOR_ROTOR_INERTIA_KG_M2 > 0.0f),
               "转矩常数和转动惯量必须为正");
_Static_assert((FOC_SPEED_KP_A_PER_RPM > 0.0f) && (FOC_SPEED_KI_A_PER_RPM_S > 0.0f),
               "速度环增益必须为正");
_Static_assert(FOC_SPEED_BOOST_TAU_MS > 0.0f && FOC_SPEED_BOOST_RATIO > 0.0f &&
               FOC_SPEED_BOOST_LIMIT_A > 0.0f && FOC_SPEED_BOOST_LIMIT_A < FOC_SPEED_IQ_LIMIT_A,
               "检查低通比例支路的时间常数、增益和电流上限");
_Static_assert((FOC_SPEED_TEST_MAX_RPM > FOC_SPEED_TEST_TARGET_RPM) &&
               (FOC_SPEED_TEST_TARGET_RPM > 0.0f),
               "速度试验超速门限必须高于正目标转速");

_Static_assert(FOC_SPEED_SLOW_TARGET_RPM > 0.0f &&
               FOC_SPEED_SLOW_TARGET_RPM < FOC_SPEED_BASE_TARGET_RPM &&
               FOC_SPEED_BASE_TARGET_RPM < FOC_SPEED_TEST_MAX_RPM,
               "慢速对照必须低于常规目标");

#define BASE_KP (6.28318530718f * FOC_SPEED_BASE_BANDWIDTH_HZ / FOC_SPEED_IDEAL_GAIN_RPM_PER_S_PER_A)
#define BASE_KI (BASE_KP * (6.28318530718f * FOC_SPEED_BASE_ZERO_HZ))

// P、I 倍率彼此独立，始终以 cfg 为基准。试验档只对单次请求生效。
#define PI_PRESET(label, p, i) {label, FOC_SPEED_TEST_TARGET_RPM, \
    FOC_SPEED_PROPORTIONAL_BANDWIDTH_HZ * (p), FOC_SPEED_KP_A_PER_RPM * (p), \
    FOC_SPEED_KI_A_PER_RPM_S * (i), 0.0f}

const Foc_Speed_Config_t *Foc_Speed_Config(Foc_Speed_Profile_t profile)
{
  static const Foc_Speed_Config_t configs[] = {
    [FOC_SPEED_CONFIGURED] = PI_PRESET("cfg",     1.0f, 1.00f),
    [FOC_SPEED_I75]        = PI_PRESET("i75",     1.0f, 0.75f),
    [FOC_SPEED_I125]       = PI_PRESET("i125",    1.0f, 1.25f),
    [FOC_SPEED_P90]        = PI_PRESET("p90",     0.9f, 1.00f),
    [FOC_SPEED_P90_I75]    = PI_PRESET("p90i75",  0.9f, 0.75f),
    [FOC_SPEED_P90_I125]   = PI_PRESET("p90i125", 0.9f, 1.25f),
    [FOC_SPEED_BASE] = {"base", FOC_SPEED_BASE_TARGET_RPM, FOC_SPEED_BASE_BANDWIDTH_HZ, BASE_KP, BASE_KI, 0.0f},
    [FOC_SPEED_SLOW] = {"slow", FOC_SPEED_SLOW_TARGET_RPM, FOC_SPEED_BASE_BANDWIDTH_HZ, BASE_KP, BASE_KI, 0.0f},
    [FOC_SPEED_BOOST] = {"boost", FOC_SPEED_TEST_TARGET_RPM, FOC_SPEED_PROPORTIONAL_BANDWIDTH_HZ,
                         FOC_SPEED_KP_A_PER_RPM, FOC_SPEED_KI_A_PER_RPM_S,
                         FOC_SPEED_KP_A_PER_RPM * FOC_SPEED_BOOST_RATIO}
  };
  _Static_assert(sizeof(configs) / sizeof(configs[0]) == FOC_SPEED_PROFILE_COUNT, "检查速度档位");
  return ((unsigned)profile < FOC_SPEED_PROFILE_COUNT) ? &configs[profile] : NULL;
}

bool Foc_Speed_MotionAllowed(Foc_Speed_Profile_t profile)
{
  return profile == FOC_SPEED_CONFIGURED ||
         (profile >= FOC_SPEED_I75 && profile <= FOC_SPEED_P90_I125);
}

static Pid_t s_pid;
static float s_boost_kp;
static float s_boost_a;
static volatile Foc_Speed_Data_t s_data;

void Foc_Speed_Begin(const Foc_Speed_Config_t *config)
{
  uint32_t primask;

  if (config == NULL) { Foc_Speed_Disable(); return; }
  Pid_Init(&s_pid, config->kp, config->ki, 0.0f);
  s_boost_kp = config->boost_kp;
  s_boost_a = 0.0f;
  Pid_SetOutputLimits(&s_pid, FOC_SPEED_IQ_LIMIT_A, -FOC_SPEED_IQ_LIMIT_A);
  Pid_SetSetpoint(&s_pid, 0.0f);

  primask = __get_PRIMASK();
  __disable_irq();
  s_data = (Foc_Speed_Data_t){0};
  s_data.enabled = 1U;
  __set_PRIMASK(primask);
}

float Foc_Speed_Update(float target_rpm, float feedback_rpm, float dt_s,
                       float iq_before_a, uint32_t current_count, bool holding)
{
  float iq_ref;
  uint32_t primask;

  if (s_data.enabled == 0U) { return NAN; }

  float error = target_rpm - feedback_rpm;
  if (holding && (s_boost_kp > 0.0f))
  {
    // 只滤附加支路。原反馈和全部超速判断仍使用未滤波的测量值。
    float next = Filter_LowPass(s_boost_a, s_boost_kp * error, dt_s * 1000.0f,
                                FOC_SPEED_BOOST_TAU_MS);
    if (next > FOC_SPEED_BOOST_LIMIT_A) { next = FOC_SPEED_BOOST_LIMIT_A; }
    if (next < -FOC_SPEED_BOOST_LIMIT_A) { next = -FOC_SPEED_BOOST_LIMIT_A; }
    s_boost_a = next;
  }
  else { s_boost_a = 0.0f; }

  Pid_SetSetpoint(&s_pid, target_rpm);
  iq_ref = Pid_UpdateWithBias(&s_pid, feedback_rpm, dt_s, s_boost_a);
  if (!isfinite(iq_ref))
  {
    Foc_Speed_Disable();
    return NAN;
  }

  primask = __get_PRIMASK();
  __disable_irq();
  s_data.iq_before_a = iq_before_a;
  s_data.current_count = current_count;
  s_data.target_rpm = target_rpm;
  s_data.feedback_rpm = feedback_rpm;
  s_data.error_rpm = error;
  s_data.iq_ref_a = iq_ref;
  s_data.p_output_a = s_pid.kp * error + s_boost_a;
  s_data.i_output_a = Pid_GetIntegralOutput(&s_pid);
  s_data.update_count++;
  if (fabsf(iq_ref) >= FOC_SPEED_IQ_LIMIT_A)
  {
    s_data.limit_cycles++;
  }
  __set_PRIMASK(primask);
  return iq_ref;
}

void Foc_Speed_Disable(void)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  s_data.enabled = 0U;
  s_data.iq_ref_a = 0.0f;
  s_data.p_output_a = 0.0f;
  s_data.i_output_a = 0.0f;
  __set_PRIMASK(primask);
}

void Foc_Speed_GetData(Foc_Speed_Data_t *data)
{
  uint32_t primask;

  if (data == NULL)
  {
    return;
  }
  primask = __get_PRIMASK();
  __disable_irq();
  *data = s_data;
  __set_PRIMASK(primask);
}
