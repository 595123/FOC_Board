// 基于 2 kHz 原始编码器测速结果的 1 kHz 速度 PI 外环。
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

static Pid_t s_pid;
static volatile Foc_Speed_Data_t s_data;
static volatile uint8_t s_enabled;

void Foc_Speed_Begin(void)
{
  uint32_t primask;

  // Pid_Init 在任务上下文读取当前 tick，同时复位积分、上次误差和输出。
  Pid_Init(&s_pid, FOC_SPEED_KP_A_PER_RPM, FOC_SPEED_KI_A_PER_RPM_S, 0.0f);
  Pid_SetOutputLimits(&s_pid, FOC_SPEED_IQ_LIMIT_A, -FOC_SPEED_IQ_LIMIT_A);
  Pid_SetSetpoint(&s_pid, 0.0f);

  primask = __get_PRIMASK();
  __disable_irq();
  s_data = (Foc_Speed_Data_t){0};
  s_data.enabled = 1U;
  s_enabled = 1U;
  __set_PRIMASK(primask);
}

float Foc_Speed_Update(float target_rpm, float feedback_rpm)
{
  float iq_ref;
  uint32_t primask;

  if (s_enabled == 0U)
  {
    return 0.0f;
  }
  if (!isfinite(target_rpm) || !isfinite(feedback_rpm))
  {
    Foc_Speed_Disable();
    return 0.0f;
  }

  Pid_SetSetpoint(&s_pid, target_rpm);
  iq_ref = Pid_Update(&s_pid, feedback_rpm);
  if (!isfinite(iq_ref))
  {
    Foc_Speed_Disable();
    return 0.0f;
  }

  primask = __get_PRIMASK();
  __disable_irq();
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
  s_enabled = 0U;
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
