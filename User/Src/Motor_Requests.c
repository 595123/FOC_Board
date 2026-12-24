// 请求只在此处登记与取出；控制台/按键上下文不直接操作 PWM 或保护状态。
#include "Motor_Requests.h"
#include "motor_openloop.h"
#include "Encoder_Task.h"
#include "Foc_Diagnostics.h"
#include "Key_Task.h"
#include "Motor_Protection.h"
#include "FreeRTOS.h"
#include "task.h"

static volatile Motor_Request_t s_pending_request = MOTOR_REQUEST_NONE;
static volatile uint8_t s_pending_iq_step = 0U;
static uint32_t s_key_seen = 0U;   // 最近已处理的实体按键累计次数

void Motor_OpenLoop_RequestStart(void)
{
  taskENTER_CRITICAL();
  if ((s_pending_request != MOTOR_REQUEST_STOP) &&
      (s_pending_request != MOTOR_REQUEST_FOC_CAL) &&
      (s_pending_request != MOTOR_REQUEST_FOC_VERIFY) &&
      (s_pending_request != MOTOR_REQUEST_FOC_CURRENT) &&
      (s_pending_request != MOTOR_REQUEST_FOC_IQ_STEPS) &&
      (s_pending_request != MOTOR_REQUEST_FOC_SPEED))
  {
    s_pending_request = MOTOR_REQUEST_START;
  }
  taskEXIT_CRITICAL();
}

void Motor_OpenLoop_RequestStop(void)
{
  taskENTER_CRITICAL();
  s_pending_request = MOTOR_REQUEST_STOP;
  taskEXIT_CRITICAL();
}

// 以下两个条件函数必须在 taskENTER_CRITICAL() 内调用，调用者再一次性提交请求。
// 状态 3 是保护停机后的待机状态；重新启动由 Motor_Protection_Begin() 重新检查板级条件。
static bool motor_request_idle_locked(void)
{
  return (((g_ol_state == 0U) || (g_ol_state == 3U)) &&
          (s_pending_request == MOTOR_REQUEST_NONE) &&
          !Motor_Protection_Active());
}

static bool motor_foc_request_allowed_locked(void)
{
  Encoder_FocCalibration_t calibration;

  // 每次上电的标定结果在 RAM 中；未标定只允许执行 enc foccal。
  return motor_request_idle_locked() && Encoder_GetFocCalibration(&calibration);
}

bool Motor_OpenLoop_RequestFocCalibration(void)
{
  bool accepted = false;

  // 标定不能与普通开环输出共用 PWM，只在真正空闲时接受。
  taskENTER_CRITICAL();
  if (motor_request_idle_locked())
  {
    s_pending_request = MOTOR_REQUEST_FOC_CAL;
    accepted = true;
  }
  taskEXIT_CRITICAL();
  return accepted;
}

bool Motor_OpenLoop_RequestFocVerification(void)
{
  bool accepted = false;

  taskENTER_CRITICAL();
  if (motor_foc_request_allowed_locked())
  {
    s_pending_request = MOTOR_REQUEST_FOC_VERIFY;
    accepted = true;
  }
  taskEXIT_CRITICAL();
  return accepted;
}

bool Motor_OpenLoop_RequestFocCurrentTest(void)
{
  bool accepted = false;

  taskENTER_CRITICAL();
  if (motor_foc_request_allowed_locked())
  {
    s_pending_request = MOTOR_REQUEST_FOC_CURRENT;
    accepted = true;
  }
  taskEXIT_CRITICAL();
  return accepted;
}

bool Motor_OpenLoop_RequestFocIqStep(uint8_t step_index)
{
  bool accepted = false;

  if ((step_index < 1U) || (step_index > FOC_IQ_STEP_COUNT))
  {
    return false;
  }
  taskENTER_CRITICAL();
  if (motor_foc_request_allowed_locked())
  {
    // 档位和请求在同一个临界区写入，电机任务取到请求时能看到匹配的档位。
    s_pending_iq_step = step_index;
    s_pending_request = MOTOR_REQUEST_FOC_IQ_STEPS;
    accepted = true;
  }
  taskEXIT_CRITICAL();
  return accepted;
}

bool Motor_OpenLoop_RequestFocSpeedTest(void)
{
  bool accepted = false;

  taskENTER_CRITICAL();
  if (motor_foc_request_allowed_locked())
  {
    s_pending_request = MOTOR_REQUEST_FOC_SPEED;
    accepted = true;
  }
  taskEXIT_CRITICAL();
  return accepted;
}

Motor_Request_t Motor_Request_Take(uint8_t running)
{
  Motor_Request_t request;
  uint32_t key_count;
  uint8_t key_pressed;

  taskENTER_CRITICAL();
  request = s_pending_request;
  s_pending_request = MOTOR_REQUEST_NONE;
  key_count = Key_GetPressCount();
  key_pressed = (key_count != s_key_seen) ? 1U : 0U;
  s_key_seen = key_count;
  taskEXIT_CRITICAL();

  /* 实体按键按当前运行阶段切换启停，同时收到请求时优先处理停止。 */
  if ((request == MOTOR_REQUEST_STOP) || ((key_pressed != 0U) && (running != 0U)))
  {
    return MOTOR_REQUEST_STOP;
  }
  // 标定、验证和三类闭环试验共用同一套 FOC 输出，原样交给电机任务处理。
  if ((request >= MOTOR_REQUEST_FOC_CAL) &&
      (request <= MOTOR_REQUEST_FOC_SPEED))
  {
    return request;
  }
  if ((request == MOTOR_REQUEST_START) || (key_pressed != 0U))
  {
    return MOTOR_REQUEST_START;
  }
  return MOTOR_REQUEST_NONE;
}

uint8_t Motor_Request_GetIqStep(void)
{
  return s_pending_iq_step;
}
