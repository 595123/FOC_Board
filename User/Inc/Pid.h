#ifndef PID_H
#define PID_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32g4xx_hal.h"
#include "FreeRTOS.h"

// 通用时间步进 PID。增益单位由使用场景决定：本例速度环 Kp=A/rpm、Ki=A/(rpm·s)。
// Pid_Update 使用 FreeRTOS tick。带 Dt 的接口由调用者传入实测间隔（s）。
typedef struct
{
  float kp;               // 比例增益
  float ki;               // 积分增益，与 kp 使用相同的误差/时间量纲
  float kd;               // 微分增益
  float setpoint;         // 当前设定值
  TickType_t previous_tick; // 上次有效计算时刻
  float previous_error;   // 上次误差值，用于梯形积分和微分
  float integral_error;   // 累积的 ∫误差 dt，不是已经乘 Ki 的电流
  float output_max;       // 输出上限
  float output_min;       // 输出下限
  float last_output;      // 上次输出，dt=0 或数值异常时保持
} Pid_t;

// 初始化清零误差、积分和上次输出；随后可按需要设置设定值和输出限幅。
void Pid_Init(Pid_t *pid, float kp, float ki, float kd);
void Pid_SetSetpoint(Pid_t *pid, float setpoint);
void Pid_SetOutputLimits(Pid_t *pid, float upper, float lower);

// 根据反馈值计算一次 PID 输出。积分采用梯形法，Ki>0 时只扣除本拍推向饱和的多余积分。
float Pid_Update(Pid_t *pid, float feedback);

// 传感器有时间戳时由调用者提供采样间隔，单位 s。失败返回 NaN，不提交状态。
// 两种时间基准不要在同一轮混用。
float Pid_UpdateWithDt(Pid_t *pid, float feedback, float dt_s);

// 附加输出与 PID 同量纲，在统一限幅和抗积分饱和之前相加。
float Pid_UpdateWithBias(Pid_t *pid, float feedback, float dt_s, float bias);

// 取得当前积分项输出（Ki×integral_error），用于遥测或调试观察。
float Pid_GetIntegralOutput(const Pid_t *pid);

#ifdef __cplusplus
}
#endif

#endif // PID_H
