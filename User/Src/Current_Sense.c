// ADC1 注入组三相电流采样与 CSA 零点校准。
#include "Current_Sense.h"
#include "adc.h"
#include "Foc_Current.h"
#include "Motor_Protection.h"
#include "stm32g4xx_hal.h"
#include <math.h>
#include <stddef.h>

// 每个 ADC 码对应的相电流，单位 A/LSB。
#define CURRENT_SENSE_A_PER_COUNT \
  (CURRENT_SENSE_VREF_V / (CURRENT_SENSE_ADC_MAX * CURRENT_SENSE_V_PER_A))

static volatile Current_Sense_Data_t s_data;
// s_offset_counts 为本轮保护与电流换算所用的浮点零点，offset_raw 仅供串口显示。
static volatile float s_offset_counts[CURRENT_SENSE_PHASES];
static volatile uint8_t s_skip_first;
static volatile bool s_have_reference;
static float s_reference[CURRENT_SENSE_PHASES]; // 本次上电首个合格零点，后续复检不滚动

// ADC1 中断只累计整数统计量，收满后冻结。窗口检查和除法留给调用方，
// 避免在 20 kHz 中断里做校准决策，启动时还须由电机任务确认转子静止。
typedef struct
{
  uint32_t sum;
  uint32_t first_half;
  uint16_t minimum;
  uint16_t maximum;
} ZeroWindow_t;

static volatile ZeroWindow_t s_window[CURRENT_SENSE_PHASES];
static volatile uint16_t s_cal_count;
static volatile uint16_t s_settle;
static volatile bool s_cal_active;
static volatile uint32_t s_cal_last_ms;
static uint32_t s_cal_start_ms;

_Static_assert(CURRENT_SENSE_CAL_SAMPLES > 0U && CURRENT_SENSE_CAL_SAMPLES % 2U == 0U,
               "zero check requires two equal half windows");

// 20 kHz 运行期间，超过 1 ms 没有新帧时不再发布旧电流。
static bool sample_is_fresh(const volatile Current_Sense_Data_t *data)
{
  return (data->valid != 0U) && ((uint32_t)(HAL_GetTick() - data->sample_ms) <= 1U);
}

static void clear_currents(void)
{
  s_data.valid = 0U;
  for (uint32_t phase = 0U; phase < CURRENT_SENSE_PHASES; phase++)
  {
    s_data.current_a[phase] = 0.0f;
  }
}

void Current_Sense_Invalidate(void)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  if (s_data.cal_result == CURRENT_SENSE_CAL_BUSY)
  {
    // 保护关断也会走到这里，下一轮启动不能接着使用本轮未提交的窗口。
    s_cal_active = false;
    s_data.cal_result = CURRENT_SENSE_CAL_FAULT;
  }
  clear_currents();
  // ES0431 2.5.9：停采超过 1 ms 后第一次转换可能有误，整组三相一起丢弃。
  s_skip_first = 1U;
  __set_PRIMASK(primask);
}

uint8_t Current_Sense_Init(void)
{
  uint32_t primask = __get_PRIMASK();

  // 上电初始化阶段，先清理校准状态，再启动 ADC1。
  __disable_irq();
  s_skip_first = 1U;
  s_have_reference = false;
  s_cal_active = false;
  s_data.sample_count = 0U;
  s_data.adc_ready = 0U;
  s_data.calibrated = 0U;
  s_data.cal_attempts = 0U;
  s_data.cal_result = CURRENT_SENSE_CAL_NONE;
  clear_currents();
  __set_PRIMASK(primask);

  if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK)
  {
    s_data.cal_result = CURRENT_SENSE_CAL_NO_ADC;
    return 0U;
  }

  __HAL_ADC_CLEAR_FLAG(&hadc1, ADC_FLAG_JEOC | ADC_FLAG_JEOS);
  if (HAL_ADCEx_InjectedStart_IT(&hadc1) != HAL_OK)
  {
    s_data.cal_result = CURRENT_SENSE_CAL_NO_ADC;
    return 0U;
  }

  s_data.adc_ready = 1U;
  return 1U;
}

bool Current_Sense_GetData(Current_Sense_Data_t *data)
{
  uint32_t primask;

  if (data == NULL)
  {
    return false;
  }

  // ADC 注入完成中断优先级为 0，高于 FreeRTOS 临界区屏蔽范围，这里用 PRIMASK 保护整份快照。
  primask = __get_PRIMASK();
  __disable_irq();
  *data = s_data;
  __set_PRIMASK(primask);

  data->valid = sample_is_fresh(data) ? 1U : 0U;
  return data->valid != 0U;
}

uint8_t Current_Sense_IsAdcReady(void)
{
  return s_data.adc_ready;
}

uint8_t Current_Sense_IsReady(void)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  uint8_t ready = sample_is_fresh(&s_data) ? 1U : 0U;
  __set_PRIMASK(primask);
  return ready;
}

void Current_Sense_CalibrationStart(bool startup)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  clear_currents();
  s_data.calibrated = 0U;
  s_data.cal_result = CURRENT_SENSE_CAL_BUSY;
  s_data.cal_attempts++;
  s_cal_count = 0U;
  s_settle = startup ? CURRENT_ZERO_SETTLE_SAMPLES : 0U;
  // 不改动上次合格零点。复检中途异常时仍可查看 zero，ok=0 禁止使用旧电流。
  for (uint32_t i = 0; i < CURRENT_SENSE_PHASES; i++)
  {
    s_window[i] = (ZeroWindow_t){.minimum = UINT16_MAX};
  }
  s_cal_start_ms = HAL_GetTick();
  s_cal_last_ms = s_cal_start_ms;
  s_cal_active = true;
  __set_PRIMASK(primask);
}

void Current_Sense_CalibrationAbort(uint8_t reason)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  s_cal_active = false;
  s_data.cal_result = reason;
  s_data.calibrated = 0U;
  clear_currents();
  __set_PRIMASK(primask);
}

uint8_t Current_Sense_CalibrationResult(void)
{
  return s_data.cal_result;
}

static uint8_t validate_zero(float average[CURRENT_SENSE_PHASES])
{
  float minimum_v = CURRENT_SENSE_VREF_V;
  float maximum_v = 0.0f;
  for (uint32_t i = 0; i < CURRENT_SENSE_PHASES; i++)
  {
    ZeroWindow_t window = s_window[i];
    average[i] = (float)window.sum / CURRENT_SENSE_CAL_SAMPLES;
    float voltage = average[i] * CURRENT_SENSE_VREF_V / CURRENT_SENSE_ADC_MAX;
    if (fabsf(voltage - CURRENT_SENSE_ZERO_V) > CURRENT_SENSE_ZERO_TOL_V)
      return CURRENT_SENSE_CAL_RANGE;
    if (voltage < minimum_v) { minimum_v = voltage; }
    if (voltage > maximum_v) { maximum_v = voltage; }

    // 峰峰值检查尖峰，前后半窗均值差检查仍在衰减的电流。
    // 总和减两倍前半和等于后半和减前半和。用浮点相减，避免负值被无符号回绕。
    float drift = (window.sum - 2.0f * window.first_half) / (CURRENT_SENSE_CAL_SAMPLES / 2U);
    if (((uint32_t)window.maximum - window.minimum > CURRENT_ZERO_MAX_SPAN) ||
        (fabsf(drift) > CURRENT_ZERO_MAX_DRIFT))
      return CURRENT_SENSE_CAL_UNSTABLE;
    // 固定参考可拦住多次启动时同方向累积的小偏移。此检查无法区分微小直流与零漂。
    if (s_have_reference && fabsf(average[i] - s_reference[i]) > CURRENT_ZERO_MAX_SHIFT)
      return CURRENT_SENSE_CAL_SHIFT;
  }
  return (maximum_v - minimum_v > CURRENT_SENSE_SPREAD_TOL_V)
             ? CURRENT_SENSE_CAL_SPREAD : CURRENT_SENSE_CAL_OK;
}

uint8_t Current_Sense_CalibrationPoll(void)
{
  float average[CURRENT_SENSE_PHASES];
  uint8_t result;
  if (s_data.cal_result != CURRENT_SENSE_CAL_BUSY) { return s_data.cal_result; }

  // 总时限限制整个采集过程，帧间时限另行检测 ADC 中途停采。
  // 读取时若中断跨毫秒更新了采样时间，则重读，避免上电轮询时频繁屏蔽中断。
  uint32_t last, now;
  do
  {
    last = s_cal_last_ms;
    now = HAL_GetTick();
  } while (last != s_cal_last_ms);
  if (!s_data.adc_ready) { result = CURRENT_SENSE_CAL_NO_ADC; }
  else if (!Motor_Protection_Active()) { result = CURRENT_SENSE_CAL_FAULT; }
  else if (((uint32_t)(now - s_cal_start_ms) >= CURRENT_SENSE_CAL_TIMEOUT_MS) ||
           ((uint32_t)(now - last) > 1U))
  {
    result = CURRENT_SENSE_CAL_TIMEOUT;
  }
  else if (s_cal_count < CURRENT_SENSE_CAL_SAMPLES) { return CURRENT_SENSE_CAL_BUSY; }
  else { result = validate_zero(average); }

  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  // 窗口检查期间 nFAULT、过流或板级保护可能已经关断输出。
  if (!Motor_Protection_Active() || (s_data.cal_result != CURRENT_SENSE_CAL_BUSY) ||
      ((TIM1->BDTR & TIM_BDTR_MOE) == 0U))
  {
    result = CURRENT_SENSE_CAL_FAULT;
  }
  s_cal_active = false;
  if (result == CURRENT_SENSE_CAL_OK)
  {
    // 三路一起更新，ADC1 不会读到由两轮零点混用的一帧。
    for (uint32_t i = 0; i < CURRENT_SENSE_PHASES; i++)
    {
      if (!s_have_reference) { s_reference[i] = average[i]; }
      s_offset_counts[i] = average[i];
      s_data.offset_v[i] = average[i] * CURRENT_SENSE_VREF_V / CURRENT_SENSE_ADC_MAX;
      s_data.offset_raw[i] = (uint16_t)(average[i] + 0.5f);
    }
    s_have_reference = true;
    s_data.calibrated = 1U;
    // valid 保持为 0，下一次中断按新零点完成独立测量后才允许启动调制。
  }
  s_data.cal_result = result;
  __set_PRIMASK(primask);
  return result;
}

const char *Current_Sense_CalResultStr(uint8_t result)
{
  static const char *const names[] = {
    "NONE", "OK", "NO_ADC", "TIMEOUT", "RANGE", "SPREAD", "FAULT",
    "BUSY", "ENC", "MOVING", "UNSTABLE", "SHIFT"
  };

  if (result >= (uint8_t)(sizeof(names) / sizeof(names[0])))
  {
    return "?";
  }
  return names[result];
}

void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  uint16_t raw[CURRENT_SENSE_PHASES];

  // 停机时可能还有最后一个在途序列，不能让它把旧电流重新标成有效。
  if ((hadc != &hadc1) || ((TIM1->BDTR & TIM_BDTR_MOE) == 0U))
  {
    return;
  }
  // 首帧按勘误丢弃。此时保持零占空比，motor_start 必须等到后续有效帧才允许调制。
  if (s_skip_first != 0U)
  {
    s_skip_first = 0U;
    return;
  }

  // 三路注入通道按 rank1=A、rank2=B、rank3=C 完成，JEOS 只触发一次本回调。
  raw[0] = (uint16_t)ADC1->JDR1;
  raw[1] = (uint16_t)ADC1->JDR2;
  raw[2] = (uint16_t)ADC1->JDR3;
  float measured[CURRENT_SENSE_PHASES];
  s_data.callback_cnt = (uint16_t)TIM1->CNT;
  s_data.counting_down = ((TIM1->CR1 & TIM_CR1_DIR) != 0U) ? 1U : 0U;
  s_data.trigger_cnt = (uint16_t)TIM1->CCR4;

  for (uint32_t phase = 0U; phase < CURRENT_SENSE_PHASES; phase++)
  {
    // 复检期间仍按上次合格零点保护，仅首次校零前用标称中点。
    float zero = s_have_reference ? s_offset_counts[phase] : CURRENT_SENSE_ADC_MAX * 0.5f;
    measured[phase] = ((float)raw[phase] - zero) * CURRENT_SENSE_A_PER_COUNT;
    Motor_Fault_t fault = Motor_Protection_CheckCurrent(raw[phase], measured[phase]);
    if (fault != MOTOR_OK)
    {
      Motor_Protection_Trip(fault);
      return;
    }
  }

  uint32_t now = HAL_GetTick();
  if (s_cal_active)
  {
    // 即使已收满 128 帧，提交前仍检查 ADC 是否连续工作。
    if ((uint32_t)(now - s_cal_last_ms) > 1U)
    {
      Current_Sense_CalibrationAbort(CURRENT_SENSE_CAL_TIMEOUT);
      Motor_Protection_Trip(MOTOR_CURRENT_ADC);
      return;
    }
    s_cal_last_ms = now;
    if (s_settle > 0U) { s_settle--; }
    else if (s_cal_count < CURRENT_SENSE_CAL_SAMPLES)
    {
      for (uint32_t i = 0; i < CURRENT_SENSE_PHASES; i++)
      {
        s_window[i].sum += raw[i];
        if (s_cal_count < CURRENT_SENSE_CAL_SAMPLES / 2U) { s_window[i].first_half += raw[i]; }
        if (raw[i] < s_window[i].minimum) { s_window[i].minimum = raw[i]; }
        if (raw[i] > s_window[i].maximum) { s_window[i].maximum = raw[i]; }
      }
      s_cal_count++;
    }
  }

  // 遥测与过流共用 measured，每相仅减自己的零点，保留可用于诊断的三相和。
  for (uint32_t i = 0; i < CURRENT_SENSE_PHASES; i++)
  {
    s_data.raw[i] = raw[i];
    if (s_data.calibrated) { s_data.current_a[i] = measured[i]; }
  }
  if (s_data.calibrated)
  {
    s_data.sample_ms = now;
    s_data.valid = 1U;
  }
  s_data.sample_count++;
  // 三相测量已发布后，由最高优先级 ADC 中断直接完成本周期的 FOC 电流环。
  if ((s_data.calibrated != 0U) && (Foc_Current_IsActive() != 0U))
  {
    Foc_Current_IsrSample(s_data.current_a);
  }
}
