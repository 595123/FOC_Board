// 请求只在此处登记与取出；控制台/按键上下文不直接操作 PWM 或保护状态。
#include "Motor_Requests.h"
#include "motor_openloop.h"
#include "Encoder_Task.h"
#include "Foc_Diagnostics.h"
#include "Key_Task.h"
#include "Motor_Protection.h"
#include "FreeRTOS.h"
#include "task.h"

static Motor_Command_t s_pending;
static uint32_t s_key_seen;

static bool request_if_idle(Motor_Command_t command, bool require_calibration)
{
  bool accepted = false;
  Encoder_FocCalibration_t calibration;
  taskENTER_CRITICAL();
  if (((g_ol_state == 0U) || (g_ol_state == 3U)) &&
      (s_pending.type == MOTOR_REQUEST_NONE) && !Motor_Protection_Active() &&
      (!require_calibration || Encoder_GetFocCalibration(&calibration)))
  {
    s_pending = command;
    accepted = true;
  }
  taskEXIT_CRITICAL();
  return accepted;
}

bool Motor_OpenLoop_RequestStart(void)
{
  return request_if_idle((Motor_Command_t){.type = MOTOR_REQUEST_START}, false);
}

void Motor_OpenLoop_RequestStop(void)
{
  taskENTER_CRITICAL();
  s_pending = (Motor_Command_t){.type = MOTOR_REQUEST_STOP};
  taskEXIT_CRITICAL();
}

bool Motor_OpenLoop_RequestFocCalibration(void)
{
  return request_if_idle((Motor_Command_t){.type = MOTOR_REQUEST_FOC_CAL}, false);
}

bool Motor_OpenLoop_RequestFocCalibrationCheck(void)
{
  return request_if_idle((Motor_Command_t){.type = MOTOR_REQUEST_FOC_CAL, .check_first = true}, false);
}

bool Motor_OpenLoop_RequestFocVerification(void)
{
  return request_if_idle((Motor_Command_t){.type = MOTOR_REQUEST_FOC_VERIFY}, true);
}

bool Motor_OpenLoop_RequestFocCurrentTest(void)
{
  return request_if_idle((Motor_Command_t){.type = MOTOR_REQUEST_FOC_CURRENT}, true);
}

bool Motor_OpenLoop_RequestFocIqStep(uint8_t step_index)
{
  if ((step_index < 1U) || (step_index > FOC_IQ_STEP_COUNT)) { return false; }
  return request_if_idle((Motor_Command_t){.type = MOTOR_REQUEST_FOC_IQ_STEPS,
                                          .iq_step = step_index}, true);
}

bool Motor_OpenLoop_RequestFocSpeedTest(Foc_Speed_Profile_t profile)
{
  if (Foc_Speed_Config(profile) == NULL) { return false; }
  return request_if_idle((Motor_Command_t){.type = MOTOR_REQUEST_FOC_SPEED,
                                          .speed_profile = profile}, true);
}

bool Motor_OpenLoop_RequestFocMotionTest(Foc_Speed_Profile_t profile)
{
  if (!Foc_Speed_MotionAllowed(profile)) { return false; }
  return request_if_idle((Motor_Command_t){.type = MOTOR_REQUEST_FOC_MOTION,
                                          .speed_profile = profile}, true);
}

static Motor_Command_t take_locked(bool running)
{
  Motor_Command_t command = s_pending;
  uint32_t count = Key_GetPressCount();
  bool pressed = count != s_key_seen;
  s_key_seen = count;
  s_pending = (Motor_Command_t){0};
  if ((command.type == MOTOR_REQUEST_STOP) || (pressed && running))
  {
    command.type = MOTOR_REQUEST_STOP;
  }
  else if (pressed && (command.type == MOTOR_REQUEST_NONE))
  {
    command.type = MOTOR_REQUEST_START;
  }
  return command;
}

Motor_Command_t Motor_Request_TakeIdle(void)
{
  taskENTER_CRITICAL();
  Motor_Command_t command = take_locked(false);
  // 在释放请求槽的同一临界区标忙，消除取走命令到进入启动检查之间的二次入队窗口。
  switch (command.type)
  {
    case MOTOR_REQUEST_START: g_ol_state = 1U; break;
    case MOTOR_REQUEST_FOC_CAL:
    case MOTOR_REQUEST_FOC_VERIFY: g_ol_state = 4U; break;
    case MOTOR_REQUEST_FOC_CURRENT:
    case MOTOR_REQUEST_FOC_IQ_STEPS:
    case MOTOR_REQUEST_FOC_MOTION:
    case MOTOR_REQUEST_FOC_SPEED: g_ol_state = 5U; break;
    default: break;
  }
  taskEXIT_CRITICAL();
  return command;
}

bool Motor_Request_StopRequested(void)
{
  taskENTER_CRITICAL();
  Motor_Command_t command = take_locked(true);
  taskEXIT_CRITICAL();
  return command.type == MOTOR_REQUEST_STOP;
}
