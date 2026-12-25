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
  if (pid == NULL) { return 0.0f; }
  TickType_t now = xTaskGetTickCount();
  TickType_t elapsed_ticks = now - pid->previous_tick;
  if (elapsed_ticks == 0U) { return pid->last_output; }
  float output = Pid_UpdateWithDt(pid, feedback, (float)elapsed_ticks / (float)configTICK_RATE_HZ);
  if (!isfinite(output)) { return pid->last_output; }
  pid->previous_tick = now;
  return output;
}

float Pid_UpdateWithDt(Pid_t *pid, float feedback, float dt)
{
  return Pid_UpdateWithBias(pid, feedback, dt, 0.0f);
}

float Pid_UpdateWithBias(Pid_t *pid, float feedback, float dt, float bias)
{
  if ((pid == NULL) || !isfinite(feedback) || !isfinite(pid->setpoint) ||
      !isfinite(dt) || (dt <= 0.0f) || !isfinite(bias))
  {
    return NAN;
  }

  float error = pid->setpoint - feedback;
  float error_derivative, next_integral, proportional, integral, derivative;
  float unsaturated, output;
  error_derivative = (error - pid->previous_error) / dt;
  next_integral = pid->integral_error + (error + pid->previous_error) * dt * 0.5f; // 梯形积分
  proportional = pid->kp * error + bias;
  integral = pid->ki * next_integral;
  derivative = pid->kd * error_derivative;
  unsaturated = proportional + integral + derivative;
  if (!isfinite(unsaturated)) { return NAN; }
  output = unsaturated;
  if (output < pid->output_min) { output = pid->output_min; }
  if (output > pid->output_max) { output = pid->output_max; }
  if (pid->ki > 0.0f)
  {
    // 只退回本拍推向饱和的那部分积分。瞬时 P 项越限时不能反向灌入一大笔积分。
    float increment = pid->ki * (next_integral - pid->integral_error);
    float excess = unsaturated - output;
    if (((excess > 0.0f) && (increment > 0.0f)) ||
        ((excess < 0.0f) && (increment < 0.0f)))
    {
      if (fabsf(excess) >= fabsf(increment)) { next_integral = pid->integral_error; }
      else { next_integral -= excess / pid->ki; }
    }
  }
  if (!isfinite(output) || !isfinite(next_integral))
  {
    return NAN;
  }

  pid->previous_error = error;
  pid->integral_error = next_integral;
  pid->last_output = output;
  return output;
}

float Pid_GetIntegralOutput(const Pid_t *pid)
{
  return (pid == NULL) ? 0.0f : (pid->ki * pid->integral_error);
}
