#ifndef MOTOR_REQUESTS_H
#define MOTOR_REQUESTS_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "Foc_Speed.h"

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
  MOTOR_REQUEST_FOC_SPEED,
  MOTOR_REQUEST_FOC_MOTION
} Motor_Request_t;

typedef struct
{
  Motor_Request_t type;
  uint8_t iq_step;
  bool check_first;
  Foc_Speed_Profile_t speed_profile;
} Motor_Command_t;

// 空闲时原子取走请求和参数并登记忙状态。运行中只处理停止。
Motor_Command_t Motor_Request_TakeIdle(void);
bool Motor_Request_StopRequested(void);

#ifdef __cplusplus
}
#endif

#endif // MOTOR_REQUESTS_H
