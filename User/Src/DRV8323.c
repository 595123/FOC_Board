// DRV8323H 控制、CSA 零点校准与 nFAULT 保护。
#include "DRV8323.h"
#include "Current_Sense.h"
#include "Motor_Protection.h"
#include "main.h"
#include "tim.h"
#include "stm32g4xx_hal.h"

#define DRV8323_TWAKE_MS          1U
#define DRV8323_CAL_SETTLE_MS     2U
#define DRV8323_CAL_PULSE_US      200U
#define DRV8323_CAL_POST_US       100U
#define DRV8323_CAL_ATTEMPTS      3U

static volatile uint32_t s_fault_count;
static volatile uint8_t s_fault_latched;
static volatile uint8_t s_fault_monitor;

static void delay_init(void)
{
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static void delay_us(uint32_t microseconds)
{
  uint32_t cycles = microseconds * (SystemCoreClock / 1000000U);
  uint32_t start = DWT->CYCCNT;

  while ((uint32_t)(DWT->CYCCNT - start) < cycles)
  {
  }
}

uint8_t DRV8323_FaultActive(void)
{
  uint8_t pin_low = (HAL_GPIO_ReadPin(DRV_nFAULT_GPIO_Port, DRV_nFAULT_Pin) == GPIO_PIN_RESET) ? 1U : 0U;

  return ((s_fault_latched != 0U) || (pin_low != 0U)) ? 1U : 0U;
}

uint32_t DRV8323_GetFaultCount(void)
{
  return s_fault_count;
}

void DRV8323_Enable(uint8_t enable)
{
  // 仅由 Motor_Protection 在屏蔽中断的启停临界区调用。
  if ((enable != 0U) && !Motor_Protection_Active()) { return; }
  // DRV 使能和失能期间 nFAULT 会因内部稳压器动作短时拉低，先关闭故障锁存。
  s_fault_monitor = 0U;
  HAL_GPIO_WritePin(DRV_EN_GPIO_Port, DRV_EN_Pin, (enable != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void DRV8323_CalEnable(uint8_t enable)
{
  HAL_GPIO_WritePin(DRV_CAL_GPIO_Port, DRV_CAL_Pin, (enable != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void pwm_outputs_off(void)
{
  TIM1->CCER &= ~(TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E);
  TIM1->BDTR &= ~TIM_BDTR_MOE;
  // 保留计数器及波谷 TRGO2，待机仍采板温和母线。PWM2 比较值超出 ARR 后
  // OC4REF 恒低，不再触发 ADC1。下个波谷同时装载三路零占空比。
  TIM1->CCR4 = TIM1_PWM_ARR + 1U;
  TIM1->CCR1 = 0U;
  TIM1->CCR2 = 0U;
  TIM1->CCR3 = 0U;
  Current_Sense_Invalidate();
}

void DRV8323_PwmStopAll(void)
{
  uint32_t primask = __get_PRIMASK();

  __disable_irq();
  pwm_outputs_off();
  __set_PRIMASK(primask);
}

uint8_t DRV8323_PwmStartAll(void)
{
  uint32_t primask;
  uint8_t fault;

  // 在同一个临界区里检查故障并写 TIM1，避免检查后、启动前被 nFAULT 中断插入。
  primask = __get_PRIMASK();
  __disable_irq();
  if (!Motor_Protection_Active())
  {
    __set_PRIMASK(primask);
    return 0U;
  }
  fault = ((s_fault_monitor == 0U) || (s_fault_latched != 0U) ||
           (HAL_GPIO_ReadPin(DRV_nFAULT_GPIO_Port, DRV_nFAULT_Pin) == GPIO_PIN_RESET)) ? 1U : 0U;
  if (fault != 0U)
  {
    if (s_fault_latched == 0U) { s_fault_count++; }
    s_fault_latched = 1U;
    Motor_Protection_Trip(MOTOR_DRIVER_FAULT);
    __set_PRIMASK(primask);
    return 0U;
  }

  TIM1->CCR1 = 0U;
  TIM1->CCR2 = 0U;
  TIM1->CCR3 = 0U;
  // 唤醒等待期间已经过多个波谷，先前的零占空比已装载。保持 RCR 相位不变。
  TIM1->CCR4 = TIM1_CURRENT_TRIGGER;
  TIM1->CCER |= (TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E);
  TIM1->BDTR |= TIM_BDTR_MOE;
  __set_PRIMASK(primask);
  return 1U;
}

uint8_t DRV8323_IsReady(void)
{
  return Current_Sense_CalibrationResult() == CURRENT_SENSE_CAL_OK;
}

uint8_t DRV8323_ArmFaultMonitor(void)
{
  uint32_t primask = __get_PRIMASK();
  uint8_t pin_low;
  uint8_t armed = 1U;

  __disable_irq();
  if (!Motor_Protection_Active())
  {
    __set_PRIMASK(primask);
    return 0U;
  }
  s_fault_latched = 0U;
  s_fault_monitor = 0U;
  pin_low = (HAL_GPIO_ReadPin(DRV_nFAULT_GPIO_Port, DRV_nFAULT_Pin) == GPIO_PIN_RESET) ? 1U : 0U;
  if (pin_low != 0U)
  {
    // tWAKE 之后 nFAULT 仍为低电平，按持久故障处理。
    s_fault_latched = 1U;
    s_fault_count++;
    armed = 0U;
    Motor_Protection_Trip(MOTOR_DRIVER_FAULT);
  }
  else
  {
    s_fault_monitor = 1U;
  }
  __set_PRIMASK(primask);
  return armed;
}

// DRV 睡眠后重新唤醒，先在无开关动作时执行芯片内部失调修整。
// CAL 短接放大器输入。释放后再测外部零点，启动复检由电机任务监测转子静止。
void DRV8323_TrimCsa(void)
{
  DRV8323_CalEnable(1U);
  delay_us(DRV8323_CAL_PULSE_US);
  DRV8323_CalEnable(0U);
  delay_us(DRV8323_CAL_POST_US);
}

void DRV8323_Init(void)
{
  delay_init();
  DRV8323_CalEnable(0U);
  Motor_Protection_End();
  (void)DRV8323_Calibrate();
}

uint8_t DRV8323_Calibrate(void)
{
  uint8_t success = 0U;
  if (Motor_Protection_Active()) { return 0U; }
  if (Current_Sense_IsAdcReady() == 0U)
  {
    Current_Sense_CalibrationAbort(CURRENT_SENSE_CAL_NO_ADC);
    return 0U;
  }

  // 先唤醒 DRV 并等待 tWAKE；输入内部下拉使三低侧先导通，再启动 TIM1 输出低电平。
  if (!Motor_Protection_Begin()) { return 0U; }
  HAL_Delay(DRV8323_TWAKE_MS);
  HAL_Delay(DRV8323_CAL_SETTLE_MS);

  if ((DRV8323_ArmFaultMonitor() == 0U) || (DRV8323_PwmStartAll() == 0U))
  {
    Current_Sense_CalibrationAbort(CURRENT_SENSE_CAL_FAULT);
  }
  else
  {
    for (uint8_t attempt = 0U; attempt < DRV8323_CAL_ATTEMPTS; attempt++)
    {
      DRV8323_TrimCsa();

      if (!Motor_Protection_Active() || (DRV8323_FaultActive() != 0U))
      {
        Current_Sense_CalibrationAbort(CURRENT_SENSE_CAL_FAULT);
        break;
      }

      // 调度器尚未启动。上电保持静止，保留原来的校准重试次数。
      Current_Sense_CalibrationStart(false);
      uint8_t result;
      do
      {
        result = Current_Sense_CalibrationPoll();
      } while (result == CURRENT_SENSE_CAL_BUSY);
      if (result == CURRENT_SENSE_CAL_OK)
      {
        if (!Motor_Protection_Active() || (DRV8323_FaultActive() != 0U))
        {
          Current_Sense_CalibrationAbort(CURRENT_SENSE_CAL_FAULT);
        }
        else
        {
          success = 1U;
        }
        break;
      }
      if (!Motor_Protection_Active() || (DRV8323_FaultActive() != 0U))
      {
        Current_Sense_CalibrationAbort(CURRENT_SENSE_CAL_FAULT);
        break;
      }
    }
  }

  // 校准失败保留原因，后续仅由新的启动请求重试。
  DRV8323_CalEnable(0U);
  if (DRV8323_FaultActive() != 0U) { Motor_Protection_Trip(MOTOR_DRIVER_FAULT); }
  if (success == 0U) { Motor_Protection_Trip(MOTOR_ZERO_FAULT); }
  Motor_Protection_End();
  if (Motor_Protection_Fault() != MOTOR_OK) { success = 0U; }
  return success;
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == DRV_nFAULT_Pin)
  {
    // 忽略 DRV 使能/失能瞬态，仅运行期间的下降沿作为故障处理。
    if (s_fault_monitor != 0U)
    {
      s_fault_monitor = 0U;
      s_fault_latched = 1U;
      s_fault_count++;
      // 3x PWM 关闭输出后 INHx 会被拉低，不能靠它让半桥高阻。
      // 同步撤销 ENABLE，避免等待任务调度或串口发送期间驱动器自动重试。
      Motor_Protection_Trip(MOTOR_DRIVER_FAULT);
    }
  }
}
