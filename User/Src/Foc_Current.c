// 20 kHz dq 电流 PI 闭环：Clarke、Park、双轴 PI、反 Park 与 SVPWM。
#include "Foc_Current.h"
#include "Current_Sense.h"
#include "Encoder_Task.h"
#include "Motor_Protection.h"
#include "tim.h"
#include <math.h>

#define FOC_SQRT3_OVER_2   0.86602540378f
#define FOC_INV_SQRT3      0.57735026919f
#define FOC_DUTY_MIN       0.005f
#define FOC_DUTY_MAX       ((float)TIM1_PHASE_CCR_MAX / (float)TIM1_PWM_ARR)
#define FOC_KI_TIMES_TS    (FOC_CURRENT_KI * FOC_CURRENT_TS)

// 这些是由电机本体参数生成控制器和保护参数的前提，换型时在编译期立即拦住非法组合。
_Static_assert(MOTOR_PHASE_RESISTANCE_OHM > 0.0f, "电机相电阻必须为正");
_Static_assert(MOTOR_PHASE_INDUCTANCE_H > 0.0f, "电机相电感必须为正");
_Static_assert((FOC_CURRENT_SOFT_LIMIT_A > 0.0f) &&
               (FOC_CURRENT_SOFT_LIMIT_A < MOTOR_PHASE_LIMIT_A),
               "FOC软件过流必须小于电机保护硬过流");

static volatile uint8_t s_enabled;
static volatile float s_id_ref;
static volatile float s_iq_ref;
static float s_integrator_d;
static float s_integrator_q;
static volatile Foc_Current_Data_t s_data;

static uint32_t duty_to_ccr(float duty)
{
  if (duty < FOC_DUTY_MIN) { duty = FOC_DUTY_MIN; }
  if (duty > FOC_DUTY_MAX) { duty = FOC_DUTY_MAX; }
  return (uint32_t)(duty * (float)TIM1_PWM_ARR + 0.5f);
}

uint8_t Foc_Current_Start(float id_ref_a, float iq_ref_a)
{
  uint32_t primask;

  if (!isfinite(id_ref_a) || !isfinite(iq_ref_a) ||
      (fabsf(id_ref_a) > FOC_CURRENT_REF_LIMIT_A) ||
      (fabsf(iq_ref_a) > FOC_CURRENT_REF_LIMIT_A))
  {
    return 0U;
  }

  primask = __get_PRIMASK();
  __disable_irq();
  // 即使上层流程以后被改动，也不能在驱动关闭、保护会话结束或电流采样
  // 已失鲜时接管 PWM。Motor_Runtime_Start() 正常完成后这三个条件都应满足。
  if ((s_enabled != 0U) || !Motor_Protection_Active() ||
      ((TIM1->BDTR & TIM_BDTR_MOE) == 0U) || (Current_Sense_IsReady() == 0U))
  {
    __set_PRIMASK(primask);
    return 0U;
  }
  s_integrator_d = 0.0f;
  s_integrator_q = 0.0f;
  s_id_ref = id_ref_a;
  s_iq_ref = iq_ref_a;
  s_data = (Foc_Current_Data_t){0};
  s_data.id_ref = id_ref_a;
  s_data.iq_ref = iq_ref_a;
  s_data.enabled = 1U;
  s_enabled = 1U;
  __set_PRIMASK(primask);
  return 1U;
}

uint8_t Foc_Current_SetReference(float id_ref_a, float iq_ref_a)
{
  uint32_t primask;

  if (!isfinite(id_ref_a) || !isfinite(iq_ref_a) ||
      (fabsf(id_ref_a) > FOC_CURRENT_REF_LIMIT_A) ||
      (fabsf(iq_ref_a) > FOC_CURRENT_REF_LIMIT_A))
  {
    return 0U;
  }
  primask = __get_PRIMASK();
  __disable_irq();
  if ((s_enabled == 0U) || !Motor_Protection_Active() || ((TIM1->BDTR & TIM_BDTR_MOE) == 0U))
  {
    __set_PRIMASK(primask);
    return 0U;
  }
  s_id_ref = id_ref_a;
  s_iq_ref = iq_ref_a;
  __set_PRIMASK(primask);
  return 1U;
}

void Foc_Current_Stop(void)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  s_enabled = 0U;
  s_integrator_d = 0.0f;
  s_integrator_q = 0.0f;
  s_data.enabled = 0U;
  __set_PRIMASK(primask);
}

uint8_t Foc_Current_IsActive(void)
{
  return s_enabled;
}

bool Foc_Current_GetData(Foc_Current_Data_t *data)
{
  uint32_t primask;

  if (data == NULL)
  {
    return false;
  }
  primask = __get_PRIMASK();
  __disable_irq();
  *data = s_data;
  __set_PRIMASK(primask);
  return data->enabled != 0U;
}

// ADC 注入完成中断中执行。此处处于最高中断优先级，FreeRTOS 任务不会抢占。
void Foc_Current_IsrSample(const volatile float phase_current_a[3])
{
  uint32_t start_cycles;
  float theta;
  float sine;
  float cosine;
  float ia;
  float ib;
  float ic;
  float ialpha;
  float ibeta;
  float id;
  float iq;
  float id_ref;
  float iq_ref;
  float error_d;
  float error_q;
  float next_integrator_d;
  float next_integrator_q;
  float vd;
  float vq;
  float magnitude;
  float v_alpha;
  float v_beta;
  float v_a;
  float v_b;
  float v_c;
  float v_max;
  float v_min;
  float v_zero;
  float peak;
  uint8_t saturated = 0U;

  if ((s_enabled == 0U) || (phase_current_a == NULL))
  {
    return;
  }
  if ((Motor_Protection_Active() == false) || ((TIM1->BDTR & TIM_BDTR_MOE) == 0U))
  {
    Foc_Current_Stop();
    return;
  }

  start_cycles = DWT->CYCCNT;
  if (Encoder_GetElectricalAngleRadFast(&theta) == 0U)
  {
    Foc_Current_Stop();
    Motor_Protection_Trip(MOTOR_ENCODER_FAULT);
    return;
  }

  sine = sinf(theta);
  cosine = cosf(theta);
  ia = phase_current_a[0];
  ib = phase_current_a[1];
  ic = phase_current_a[2];
  peak = fmaxf(fabsf(ia), fmaxf(fabsf(ib), fabsf(ic)));
  if (peak > s_data.peak_phase_a) { s_data.peak_phase_a = peak; }
  if (!isfinite(peak) || (peak >= FOC_CURRENT_SOFT_LIMIT_A))
  {
    Foc_Current_Stop();
    Motor_Protection_Trip(MOTOR_OVERCURRENT);
    return;
  }

  // 幅值不变 Clarke：平衡三相对称正弦的电流矢量幅值等于相电流峰值。
  ialpha = (2.0f * ia - ib - ic) * (1.0f / 3.0f);
  ibeta = (ib - ic) * FOC_INV_SQRT3;
  // 正 Park 变换：把定子 αβ 电流投影到转子 d、q 轴。
  id = ialpha * cosine + ibeta * sine;
  iq = -ialpha * sine + ibeta * cosine;
  if (!isfinite(id) || !isfinite(iq))
  {
    Foc_Current_Stop();
    Motor_Protection_Trip(MOTOR_FOC_FAULT);
    return;
  }

  id_ref = s_id_ref;
  iq_ref = s_iq_ref;
  error_d = id_ref - id;
  error_q = iq_ref - iq;
  next_integrator_d = s_integrator_d + FOC_KI_TIMES_TS * error_d;
  next_integrator_q = s_integrator_q + FOC_KI_TIMES_TS * error_q;
  vd = FOC_CURRENT_KP * error_d + next_integrator_d;
  vq = FOC_CURRENT_KP * error_q + next_integrator_q;
  magnitude = sqrtf(vd * vd + vq * vq);
  if (!isfinite(magnitude))
  {
    Foc_Current_Stop();
    Motor_Protection_Trip(MOTOR_FOC_FAULT);
    return;
  }

  if (magnitude > FOC_CURRENT_VOLTAGE_LIMIT_V)
  {
    float scale = FOC_CURRENT_VOLTAGE_LIMIT_V / magnitude;
    // 条件积分：限幅周期不提交积分增量，防止给定或反电动势长时间不可达时积分饱和。
    vd *= scale;
    vq *= scale;
    saturated = 1U;
    s_data.saturated_cycles++;
  }
  else
  {
    s_integrator_d = next_integrator_d;
    s_integrator_q = next_integrator_q;
  }

  // 反 Park：转子 d、q 轴电压旋转回定子 αβ。
  v_alpha = vd * cosine - vq * sine;
  v_beta = vd * sine + vq * cosine;
  // 反 Clarke，得到三相电压参考（单位 V）。
  v_a = v_alpha;
  v_b = -0.5f * v_alpha + FOC_SQRT3_OVER_2 * v_beta;
  v_c = -0.5f * v_alpha - FOC_SQRT3_OVER_2 * v_beta;
  // 注入零序：减去三相最大、最小值的平均值。线电压不变，等效 SVPWM。
  v_max = fmaxf(v_a, fmaxf(v_b, v_c));
  v_min = fminf(v_a, fminf(v_b, v_c));
  v_zero = -0.5f * (v_max + v_min);
  {
    float inv_bus = 1.0f / FOC_CURRENT_NOMINAL_VBUS_V;
    float duty_a = 0.5f + (v_a + v_zero) * inv_bus;
    float duty_b = 0.5f + (v_b + v_zero) * inv_bus;
    float duty_c = 0.5f + (v_c + v_zero) * inv_bus;
    // 通道映射沿用原驱动：PA10=A=TIM1_CH3，PA9=B=CH2，PA8=C=CH1。
    TIM1->CCR3 = duty_to_ccr(duty_a);
    TIM1->CCR2 = duty_to_ccr(duty_b);
    TIM1->CCR1 = duty_to_ccr(duty_c);
  }

  s_data.ia = ia;
  s_data.ib = ib;
  s_data.ic = ic;
  s_data.ialpha = ialpha;
  s_data.ibeta = ibeta;
  s_data.id = id;
  s_data.iq = iq;
  s_data.id_ref = id_ref;
  s_data.iq_ref = iq_ref;
  s_data.vd = vd;
  s_data.vq = vq;
  s_data.theta_e_rad = theta;
  s_data.sample_count++;
  s_data.voltage_saturated = saturated;
  s_data.isr_cycles_last = DWT->CYCCNT - start_cycles;
  if (s_data.isr_cycles_last > s_data.isr_cycles_max)
  {
    s_data.isr_cycles_max = s_data.isr_cycles_last;
  }
}
