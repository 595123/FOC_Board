#ifndef MOTOR_REQUESTS_H
#define MOTOR_REQUESTS_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

// 单槽请求按数值区分普通启停、投运和闭环试验；不是可排队的命令历史。
typedef enum
{
  MOTOR_REQUEST_NONE,
  MOTOR_REQUEST_START,
  MOTOR_REQUEST_STOP,
  MOTOR_REQUEST_FOC_CAL,
  MOTOR_REQUEST_FOC_VERIFY,
  MOTOR_REQUEST_FOC_CURRENT,
  MOTOR_REQUEST_FOC_IQ_STEPS,
  MOTOR_REQUEST_FOC_SPEED
} Motor_Request_t;

// 仅由电机任务调用：原子取走待处理请求和按键变化，并应用停止优先规则。
Motor_Request_t Motor_Request_Take(uint8_t running);

// 取出最近一次接受的 iqstep 档位；调用时机在 Motor_Request_Take 取走请求之后。
uint8_t Motor_Request_GetIqStep(void);

#ifdef __cplusplus
}
#endif

#endif // MOTOR_REQUESTS_H
