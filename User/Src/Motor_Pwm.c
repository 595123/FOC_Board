// TIM1 三相比较值输出的唯一任务上下文入口；保留原始零写与占空比夹紧两条路径。
#include "Motor_Pwm.h"
#include "Motor_Math.h"
#include "math.h"

/* 占空比 -> CCR（d = 0.5 -> 2125） */
static uint32_t duty_to_ccr(float d)
{
  if (d < MOTOR_PWM_DUTY_MIN) { d = MOTOR_PWM_DUTY_MIN; }
  if (d > MOTOR_PWM_DUTY_MAX) { d = MOTOR_PWM_DUTY_MAX; }
  return (uint32_t)(d * (float)TIM1_PWM_ARR + 0.5f);
}

/* 三个比较值先算好再一起写。短暂禁止更新，避免波谷恰好落在两次写入中间。
 * nFAULT 抢占了占空比计算时，不再往已经关断的通道写入下一周期数据。 */
void Motor_Pwm_WriteCompare(uint32_t a, uint32_t b, uint32_t c)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  if ((TIM1->BDTR & TIM_BDTR_MOE) != 0U)
  {
    TIM1->CR1 |= TIM_CR1_UDIS;
    TIM1->CCR3 = a;  // PA10
    TIM1->CCR2 = b;  // PA9
    TIM1->CCR1 = c;  // PA8
    TIM1->CR1 &= ~TIM_CR1_UDIS;
  }
  __set_PRIMASK(primask);
}

static void set_duty(float d_a, float d_b, float d_c)
{
  Motor_Pwm_WriteCompare(duty_to_ccr(d_a), duty_to_ccr(d_b), duty_to_ccr(d_c));
}

/* 给定调制比 k 和电角度 theta，输出三相占空比
 *
 * SPWM :  d_x = 0.5 + k·cos(θ_x)
 * SVPWM:  先算三相归一化电压 v_x = cos(θ_x)，
 *         再注入零序 v0 = -(max(v)+min(v))/2，
 *         最后 d_x = 0.5 + k·(v_x + v0)
 *
 * 因为三相同时加上同一个 v0，线电压 (d_a-d_b) 完全不变，
 * 但占空比被"挤"向中间，允许 k 从 0.5 提到 1/√3≈0.577（多 15.5% 电压余量）。 */
void Motor_Pwm_Output3Phase(float k, float theta)
{
  float ca = cosf(theta);
  float cb = cosf(theta - (TWO_PI_F / 3.0f));
  float cc = cosf(theta + (TWO_PI_F / 3.0f));

#if (OL_MOD_SVPWM)
  {
    float mx = ca;
    float mn = ca;
    float v0;

    if (cb > mx) { mx = cb; }
    if (cc > mx) { mx = cc; }
    if (cb < mn) { mn = cb; }
    if (cc < mn) { mn = cc; }

    v0 = -0.5f * (mx + mn);

    set_duty(0.5f + k * (ca + v0),
             0.5f + k * (cb + v0),
             0.5f + k * (cc + v0));
  }
#else
  set_duty(0.5f + k * ca,
           0.5f + k * cb,
           0.5f + k * cc);
#endif
}
