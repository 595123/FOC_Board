// 通用 PID 数学实现，不包含硬件访问或应用层保护逻辑。
#include "Pid.h"
#include "task.h"
#include <math.h>

#define PID_DEFAULT_LIMIT 1.0e6f // 未配置上下限时的默认输出限幅

void Pid_Init(Pid_t *pid, float kp, float ki, float kd)
{
  if (pid == NULL)
  {
    return;
  }
  pid->kp = kp;
  pid->ki = ki;
  pid->kd = kd;
  pid->setpoint = 0.0f;
  pid->previous_tick = xTaskGetTickCount();
  pid->previous_error = 0.0f;
  pid->integral_error = 0.0f;
  pid->last_output = 0.0f;
  pid->output_max = +PID_DEFAULT_LIMIT;
  pid->output_min = -PID_DEFAULT_LIMIT;
}

void Pid_SetSetpoint(Pid_t *pid, float setpoint)
{
  if (pid != NULL)
  {
    pid->setpoint = setpoint;
  }
}

void Pid_SetOutputLimits(Pid_t *pid, float upper, float lower)
{
  if (pid != NULL)
  {
    pid->output_max = upper;
    pid->output_min = lower;
  }
}

float Pid_Update(Pid_t *pid, float feedback)
{
  float error;
  float dt;
  float error_derivative;
  float next_integral;
  float proportional;
  float integral;
  float derivative;
  float unsaturated;
  float output;

  if (pid == NULL)
  {
    return 0.0f;
  }
  // 非有限反馈或设定值不推进状态，避免把 NaN 写入积分器后再恢复。
  if (!isfinite(feedback) || !isfinite(pid->setpoint))
  {
    return pid->last_output;
  }

  error = pid->setpoint - feedback;
  TickType_t now = xTaskGetTickCount();
  TickType_t elapsed_ticks = now - pid->previous_tick;
  dt = (float)elapsed_ticks / (float)configTICK_RATE_HZ;
  if (dt <= 0.0f)
  {
    // 同一 tick 内重复调用时保持上次输出，不能除以零或重复积分。
    return pid->last_output;
  }

  error_derivative = (error - pid->previous_error) / dt;
  next_integral = pid->integral_error + (error + pid->previous_error) * dt * 0.5f; // 梯形积分
  proportional = pid->kp * error;
  integral = pid->ki * next_integral;
  derivative = pid->kd * error_derivative;
  unsaturated = proportional + integral + derivative;
  output = unsaturated;
  if (output < pid->output_min) { output = pid->output_min; }
  if (output > pid->output_max) { output = pid->output_max; }
  if (pid->ki > 0.0f)
  {
    // 反算法抗饱和：把被限幅器削掉的输出换算回积分状态，避免给定不可达时积分越积越大。
    next_integral -= (unsaturated - output) / pid->ki;
  }
  if (!isfinite(output) || !isfinite(next_integral))
  {
    // 增益或中间量异常时不提交坏状态，保持上次安全输出。
    return pid->last_output;
  }

  pid->previous_tick = now;
  pid->previous_error = error;
  pid->integral_error = next_integral;
  pid->last_output = output;
  return output;
}

float Pid_GetIntegralOutput(const Pid_t *pid)
{
  return (pid == NULL) ? 0.0f : (pid->ki * pid->integral_error);
}
