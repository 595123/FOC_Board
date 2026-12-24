#ifndef MOTOR_PWM_H
#define MOTOR_PWM_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "tim.h"

// OL_MOD_SVPWM = 0：纯正弦；1：零序注入，线电压等价空间矢量调制。
// 两种方式最终都写 TIM1 三个比较值，实际幅值上限受三低侧公共采样窗口约束。
#define OL_MOD_SVPWM       1

#define MOTOR_PWM_DUTY_MIN 0.005f
#define MOTOR_PWM_DUTY_MAX ((float)TIM1_PHASE_CCR_MAX / (float)TIM1_PWM_ARR)

#if (OL_MOD_SVPWM)
// 按三相最大偏移限制调制比，避免逐相削顶造成线电压失真；乘 2/sqrt(3)。
#define MOTOR_PWM_K_MAX ((MOTOR_PWM_DUTY_MAX - 0.5f) * 1.15470054f)
#else
#define MOTOR_PWM_K_MAX (MOTOR_PWM_DUTY_MAX - 0.5f)
#endif

// 直接写 TIM1 CCR3/CCR2/CCR1 的原始计数值，不经过占空比上下限夹紧。
// 用于零电流给定下的三低侧短接制动；只允许在保护仍 Active、MOE 仍开启时调用。
void Motor_Pwm_WriteCompare(uint32_t a, uint32_t b, uint32_t c);

// k 为调制幅值、theta 为电角度弧度；内部先做占空比限幅，再原子写三相 CCR。
void Motor_Pwm_Output3Phase(float k, float theta);

#ifdef __cplusplus
}
#endif

#endif // MOTOR_PWM_H
