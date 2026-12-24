#include "Motor_Protection.h"
#include "Current_Sense.h"
#include "DRV8323.h"
#include "stm32g4xx_hal.h"
#include <math.h>

// ADC1、DMA、EXTI、TIM6 和电机任务共享。临界区只操作状态和硬件，不打印或等待。
static volatile Motor_Fault_t s_board = MOTOR_BOARD_ADC;
static volatile Motor_Fault_t s_fault;
static volatile uint32_t s_board_ms;
static volatile uint8_t s_good_blocks;
static volatile bool s_active;
static volatile bool s_require_current;

static void shutdown_locked(void)
{
  s_active = false;
  s_require_current = false;
  DRV8323_PwmStopAll();
  DRV8323_Enable(0U);
}

void Motor_Protection_Trip(Motor_Fault_t reason)
{
  uint32_t mask = __get_PRIMASK();
  __disable_irq();
  if (s_active && (reason != MOTOR_OK))
  {
    s_fault = reason;
    shutdown_locked();
  }
  __set_PRIMASK(mask);
}

void Motor_Protection_End(void)
{
  uint32_t mask = __get_PRIMASK();
  __disable_irq();
  shutdown_locked();
  __set_PRIMASK(mask);
}

void Motor_Protection_BoardUpdate(Motor_Fault_t status)
{
  uint32_t mask = __get_PRIMASK();
  __disable_irq();
  uint32_t now = HAL_GetTick();
  if ((uint32_t)(now - s_board_ms) > MOTOR_BOARD_TIMEOUT_MS)
  {
    s_good_blocks = 0U;
    Motor_Protection_Trip(MOTOR_BOARD_ADC);
  }
  s_board_ms = now;
  s_board = status;
  if (status != MOTOR_OK)
  {
    s_good_blocks = 0U;
    Motor_Protection_Trip(status);
  }
  else if (s_good_blocks < MOTOR_BOARD_GOOD_BLOCKS)
  {
    s_good_blocks++;
  }
  __set_PRIMASK(mask);
}

Motor_Fault_t Motor_Protection_BoardStatus(void)
{
  uint32_t mask = __get_PRIMASK();
  __disable_irq();
  Motor_Fault_t status = s_board;
  if (((uint32_t)(HAL_GetTick() - s_board_ms) > MOTOR_BOARD_TIMEOUT_MS) ||
      ((status == MOTOR_OK) && (s_good_blocks < MOTOR_BOARD_GOOD_BLOCKS)))
  {
    status = MOTOR_BOARD_ADC;
  }
  __set_PRIMASK(mask);
  return status;
}

bool Motor_Protection_Begin(void)
{
  uint32_t mask = __get_PRIMASK();
  __disable_irq();
  bool allowed = !s_active && (Motor_Protection_BoardStatus() == MOTOR_OK) &&
                 (Current_Sense_IsAdcReady() != 0U);
  if (allowed)
  {
    s_fault = MOTOR_OK;
    s_require_current = false;
    s_active = true;
    DRV8323_Enable(1U);
  }
  __set_PRIMASK(mask);
  return allowed;
}

bool Motor_Protection_RequireCurrent(void)
{
  uint32_t mask = __get_PRIMASK();
  __disable_irq();
  if (s_active)
  {
    s_require_current = true;
    if (Current_Sense_IsReady() == 0U)
    {
      Motor_Protection_Trip(MOTOR_CURRENT_ADC);
    }
  }
  __set_PRIMASK(mask);
  return s_active;
}

// TIM6 1 ms 时基，即使任务在制动、等待串口或 DMA 中断消失也能发现失采。
void Motor_Protection_Tick(void)
{
  if (!s_active) { return; }
  // 这里只看 DMA 是否超时。板温和母线阈值仅在每 10 ms 的 DMA 回调中判定。
  uint32_t last = s_board_ms;
  if ((uint32_t)(HAL_GetTick() - last) > MOTOR_BOARD_TIMEOUT_MS)
  {
    Motor_Protection_Trip(MOTOR_BOARD_ADC);
  }
  else if (s_require_current && (Current_Sense_IsReady() == 0U))
  {
    Motor_Protection_Trip(MOTOR_CURRENT_ADC);
  }
}

Motor_Fault_t Motor_Protection_CheckCurrent(uint16_t raw, float amps)
{
  if (!isfinite(amps)) { return MOTOR_CURRENT_ADC; }
  if (fabsf(amps) >= MOTOR_PHASE_LIMIT_A) { return MOTOR_OVERCURRENT; }
  // 在 ADC 自身到达 0 / 4095 之前，放大器可能已饱和。向内取整。
  const uint32_t guard = (uint32_t)(MOTOR_CSA_HEADROOM_V * CURRENT_SENSE_ADC_MAX /
                                    CURRENT_SENSE_VREF_V + 1.0f);
  if ((raw <= guard) || (raw >= (uint32_t)CURRENT_SENSE_ADC_MAX - guard))
  {
    return MOTOR_CSA_RANGE;
  }
  return MOTOR_OK;
}

bool Motor_Protection_Active(void) { return s_active; }
Motor_Fault_t Motor_Protection_Fault(void) { return s_fault; }

const char *Motor_Protection_Name(Motor_Fault_t reason)
{
  static const char *const names[] = {
    "OK", "VBUS_LOW", "VBUS_HIGH", "TEMP_HIGH", "NTC_INVALID", "ADC2",
    "ADC1", "OVERCURRENT", "CSA_RANGE", "nFAULT", "ZERO", "ENC_FAULT", "FOC_FAULT"
  };
  return ((unsigned)reason < sizeof(names) / sizeof(names[0])) ? names[reason] : "?";
}
