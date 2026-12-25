// 1 kHz 速度 PI 外环，积分步长与编码器测速使用同一时间基准。
#include "Foc_Speed.h"
#include "Pid.h"
#include <math.h>

_Static_assert((MOTOR_TORQUE_CONSTANT_NM_PER_A > 0.0f) &&
               (MOTOR_ROTOR_INERTIA_KG_M2 > 0.0f),
               "转矩常数和转动惯量必须为正");
_Static_assert((FOC_SPEED_KP_A_PER_RPM > 0.0f) && (FOC_SPEED_KI_A_PER_RPM_S > 0.0f),
               "速度环增益必须为正");
_Static_assert((FOC_SPEED_TEST_MAX_RPM > FOC_SPEED_TEST_TARGET_RPM) &&
               (FOC_SPEED_TEST_TARGET_RPM > 0.0f),
               "速度试验超速门限必须高于正目标转速");

_Static_assert(FOC_SPEED_SLOW_TARGET_RPM > 0.0f &&
               FOC_SPEED_SLOW_TARGET_RPM < FOC_SPEED_BASE_TARGET_RPM &&
               FOC_SPEED_BASE_TARGET_RPM < FOC_SPEED_TEST_MAX_RPM,
               "慢速对照必须低于常规目标");

#define BASE_KP (6.28318530718f * FOC_SPEED_BASE_BANDWIDTH_HZ / FOC_SPEED_IDEAL_GAIN_RPM_PER_S_PER_A)
#define BASE_KI (BASE_KP * (6.28318530718f * FOC_SPEED_BASE_ZERO_HZ))

const Foc_Speed_Config_t *Foc_Speed_Config(Foc_Speed_Profile_t profile)
{
  static const Foc_Speed_Config_t configs[] = {
    [FOC_SPEED_CONFIGURED] = {"cfg", FOC_SPEED_TEST_TARGET_RPM, FOC_SPEED_PROPORTIONAL_BANDWIDTH_HZ,
                              FOC_SPEED_KP_A_PER_RPM, FOC_SPEED_KI_A_PER_RPM_S},
    [FOC_SPEED_BASE] = {"base", FOC_SPEED_BASE_TARGET_RPM, FOC_SPEED_BASE_BANDWIDTH_HZ, BASE_KP, BASE_KI},
    [FOC_SPEED_SLOW] = {"slow", FOC_SPEED_SLOW_TARGET_RPM, FOC_SPEED_BASE_BANDWIDTH_HZ, BASE_KP, BASE_KI}
  };
  return ((unsigned)profile < sizeof(configs) / sizeof(configs[0])) ? &configs[profile] : NULL;
}

static Pid_t s_pid;
static volatile Foc_Speed_Data_t s_data;

void Foc_Speed_Begin(const Foc_Speed_Config_t *config)
{
  uint32_t primask;

  if (config == NULL) { Foc_Speed_Disable(); return; }
  Pid_Init(&s_pid, config->kp, config->ki, 0.0f);
  Pid_SetOutputLimits(&s_pid, FOC_SPEED_IQ_LIMIT_A, -FOC_SPEED_IQ_LIMIT_A);
  Pid_SetSetpoint(&s_pid, 0.0f);

  primask = __get_PRIMASK();
  __disable_irq();
  s_data = (Foc_Speed_Data_t){0};
  s_data.enabled = 1U;
  __set_PRIMASK(primask);
}

float Foc_Speed_Update(float target_rpm, float feedback_rpm, float dt_s,
                       float iq_before_a, uint32_t current_count)
{
  float iq_ref;
  uint32_t primask;

  if (s_data.enabled == 0U) { return NAN; }

  Pid_SetSetpoint(&s_pid, target_rpm);
  iq_ref = Pid_UpdateWithDt(&s_pid, feedback_rpm, dt_s);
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
  s_data.error_rpm = target_rpm - feedback_rpm;
  s_data.iq_ref_a = iq_ref;
  s_data.p_output_a = s_pid.kp * s_data.error_rpm;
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
