// TIM1 波谷触发 ADC2 双通道扫描 + 循环 DMA，任务每 50 ms 换算并滤波。
#include "Sense_Task.h"
#include "adc.h"
#include "Motor_Protection.h"
#include "Signal_filter.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>

#define SENSE_ADC_MAX 4095U
#define SENSE_NTC_T25_K 298.15f
#define SENSE_KELVIN_OFFSET 273.15f
#define SENSE_RETRY_MS 1000U

enum
{
  SENSE_ADC_NTC = 0,
  SENSE_ADC_VBUS = 1,
  SENSE_ADC_CHANNELS = 2
};

// 每个半缓冲 200 组 NTC / VBUS，共约 10 ms。ISR 使用已完成的一半，
// 保护不经过遥测的中值或 100 / 500 ms 低通滤波。
#define BOARD_BLOCK_PAIRS  (20U * MOTOR_BOARD_PERIOD_MS)
#define BOARD_HALF_WORDS   (BOARD_BLOCK_PAIRS * SENSE_ADC_CHANNELS)
#define NTC_RAIL_CODES     20U
#define VBUS_PER_COUNT (SENSE_VREF_V * SENSE_VBUS_DIVIDER * SENSE_VBUS_CALIBRATION / SENSE_ADC_MAX)

static volatile uint16_t s_adc[2U * BOARD_HALF_WORDS] __attribute__((aligned(4)));
static volatile uint16_t s_block_ntc;
static volatile bool s_ntc_invalid;
static volatile uint16_t s_block_vbus;
static volatile uint32_t s_block_count;
static volatile uint8_t s_dma_failed;
static uint8_t s_started;
static volatile Sense_Data_t s_data = {.temp_c = 25.0f};

// 以下状态由采样任务独占，供每轮采样与故障恢复使用。
typedef struct
{
  Sense_Data_t data;
  Median3Filter_t vbus_median;
  Median3Filter_t ntc_median;
  TickType_t last_sample;
  uint8_t temperature_initialized;
} Sense_State_t;

static uint8_t start_sampling(void);
static float ntc_temperature(float raw);
static void update_measurements(Sense_State_t *state);
static void publish_sense(const Sense_Data_t *data);
static void handle_sampling_error(Sense_State_t *state);

static uint8_t start_sampling(void)
{
  s_dma_failed = 0U;
  if (HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED) != HAL_OK)
  {
    return 0U;
  }
  if (HAL_ADC_Start_DMA(&hadc2, (uint32_t *)s_adc, 2U * BOARD_HALF_WORDS) != HAL_OK)
  {
    (void)HAL_ADC_Stop_DMA(&hadc2);
    return 0U;
  }
  return 1U;
}

void Sense_Init(void)
{
  s_started = start_sampling();
  if (s_started != 0U)
  {
    // 等待第一批完整的 ADC2 窗口。若供电异常，保持 DRV 关闭。
    HAL_Delay(MOTOR_BOARD_PERIOD_MS * MOTOR_BOARD_GOOD_BLOCKS + 2U);
  }
}

void Sense_Task(void *argument)
{
  (void)argument;
  Sense_State_t state = {.data = {.temp_c = 25.0f}};
  TickType_t next = xTaskGetTickCount();
  uint32_t last_block = s_block_count;
  uint8_t sampling = s_started;
  state.last_sample = next;
  while (1)
  {
    if (sampling == 0U)
    {
      sampling = start_sampling();
      if (sampling == 0U)
      {
        state.data.errors++;
        publish_sense(&state.data);
        vTaskDelay(pdMS_TO_TICKS(SENSE_RETRY_MS));
        continue;
      }
      last_block = s_block_count;
    }
    // 从本次轮询重新计时，避免任务长时间被抢占后补跑并误报 DMA 超时。
    next = xTaskGetTickCount();
    (void)xTaskDelayUntil(&next, pdMS_TO_TICKS(SENSE_PERIOD_MS));
    if ((HAL_ADC_GetError(&hadc2) != HAL_ADC_ERROR_NONE) ||
        (s_dma_failed != 0U) || (s_block_count == last_block))
    {
      handle_sampling_error(&state);
      sampling = 0U;
      vTaskDelay(pdMS_TO_TICKS(SENSE_RETRY_MS));
      continue;
    }
    last_block = s_block_count;
    update_measurements(&state);
    publish_sense(&state.data);
  }
}

static float ntc_temperature(float raw)
{
  //NTC 与 ADC 共用 3V3A，分压比中的参考电压可以约去。
  //调用前已确认 raw 位于 1~4094，保证电阻和对数输入为正
  float resistance = SENSE_NTC_PULLUP_OHM * raw / ((float)SENSE_ADC_MAX - raw);
  float inverse_kelvin = (1.0f / SENSE_NTC_T25_K) +
                         logf(resistance / SENSE_NTC_R25_OHM) / SENSE_NTC_BETA_K;
  return (1.0f / inverse_kelvin) - SENSE_KELVIN_OFFSET;
}

static Motor_Fault_t board_limits(float voltage, float temperature)
{
  if (!isfinite(voltage) || !isfinite(temperature)) { return MOTOR_BOARD_ADC; }
  if (temperature >= MOTOR_TEMP_LIMIT_C) { return MOTOR_OVERTEMP; }
  if (voltage < MOTOR_VBUS_MIN_V) { return MOTOR_UNDERVOLTAGE; }
  if (voltage > MOTOR_VBUS_MAX_V) { return MOTOR_OVERVOLTAGE; }
  return MOTOR_OK;
}

static void board_block(uint32_t first)
{
  uint32_t ntc = 0U, bus = 0U;
  bool invalid_ntc = false;
  for (uint32_t i = first; i < first + BOARD_HALF_WORDS; i += SENSE_ADC_CHANNELS)
  {
    uint16_t code = s_adc[i + SENSE_ADC_NTC];
    if ((code <= NTC_RAIL_CODES) || (code >= SENSE_ADC_MAX - NTC_RAIL_CODES))
    {
      invalid_ntc = true;
    }
    ntc += code;
    bus += s_adc[i + SENSE_ADC_VBUS];
  }
  // DMA 若已绕回正在处理的半区，丢弃这批数据并停机。
  uint32_t remaining = __HAL_DMA_GET_COUNTER(hadc2.DMA_Handle);
  bool second_half_writing = (remaining > 0U) && (remaining <= BOARD_HALF_WORDS);
  if ((s_dma_failed != 0U) || (HAL_ADC_GetError(&hadc2) != HAL_ADC_ERROR_NONE) ||
      ((first == 0U) != second_half_writing))
  {
    Motor_Protection_BoardUpdate(MOTOR_BOARD_ADC);
    return;
  }
  s_block_ntc = (uint16_t)((ntc + BOARD_BLOCK_PAIRS / 2U) / BOARD_BLOCK_PAIRS);
  s_ntc_invalid = invalid_ntc;
  s_block_vbus = (uint16_t)((bus + BOARD_BLOCK_PAIRS / 2U) / BOARD_BLOCK_PAIRS);
  s_block_count++;
  Motor_Fault_t status = MOTOR_NTC_INVALID;
  if (!invalid_ntc)
  {
    status = board_limits((float)bus * (VBUS_PER_COUNT / BOARD_BLOCK_PAIRS),
                          ntc_temperature((float)ntc / BOARD_BLOCK_PAIRS));
  }
  Motor_Protection_BoardUpdate(status);
}

void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc == &hadc2) { board_block(0U); }
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc == &hadc2) { board_block(BOARD_HALF_WORDS); }
}

void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc == &hadc2)
  {
    s_dma_failed = 1U;
    Motor_Protection_BoardUpdate(MOTOR_BOARD_ADC);
  }
  else if (hadc == &hadc1)
  {
    Motor_Protection_Trip(MOTOR_CURRENT_ADC);
  }
}

static void publish_sense(const Sense_Data_t *data)
{
  // 用临界区保证其他任务读取到完整的一轮结果。
  taskENTER_CRITICAL();
  s_data = *data;
  taskEXIT_CRITICAL();
}

static void handle_sampling_error(Sense_State_t *state)
{
  // 停止 DMA 前先发布错误，并在恢复后从新样本重新建立滤波初值。
  Motor_Protection_BoardUpdate(MOTOR_BOARD_ADC);
  state->data.ready = 0U;
  state->data.ntc_valid = 0U;
  state->data.errors++;
  state->vbus_median.initialized = 0U;
  state->ntc_median.initialized = 0U;
  state->temperature_initialized = 0U;
  publish_sense(&state->data);
  (void)HAL_ADC_Stop_DMA(&hadc2);
}

static void update_measurements(Sense_State_t *state)
{
  Sense_Data_t *data = &state->data;
  TickType_t now = xTaskGetTickCount();
  float elapsed_ms = (float)(TickType_t)(now - state->last_sample) *
                     (1000.0f / (float)configTICK_RATE_HZ);
  state->last_sample = now;

  taskENTER_CRITICAL();
  bool invalid_ntc = s_ntc_invalid;
  data->raw_ntc = s_block_ntc;
  data->raw_vbus = s_block_vbus;
  taskEXIT_CRITICAL();

  float vbus_code = Filter_Median3(&state->vbus_median, (float)data->raw_vbus);
  float vbus = vbus_code * VBUS_PER_COUNT;

  if (data->ready == 0U)
  {
    data->vbus_v = vbus;
  }
  else
  {
    data->vbus_v = Filter_LowPass(data->vbus_v, vbus, elapsed_ms, SENSE_VBUS_FILTER_TAU_MS);
  }

  data->ntc_valid = invalid_ntc ? 0U : 1U;
  if (data->ntc_valid != 0U)
  {
    uint16_t ntc_code = (uint16_t)Filter_Median3(&state->ntc_median, (float)data->raw_ntc);
    float temperature = ntc_temperature(ntc_code);

    // 首次有效温度直接作为滤波初值，之后按实际时间间隔低通。
    if (state->temperature_initialized == 0U)
    {
      data->temp_c = temperature;
      state->temperature_initialized = 1U;
    }
    else
    {
      data->temp_c = Filter_LowPass(data->temp_c, temperature, elapsed_ms, SENSE_TEMP_FILTER_TAU_MS);
    }
  }
  else
  {
    // 原始码触及量程边界时标记异常，恢复有效采样后重新建立滤波初值。
    state->ntc_median.initialized = 0U;
    state->temperature_initialized = 0U;
  }
  data->ready = 1U;
}

bool Sense_GetData(Sense_Data_t *data)
{
  if (data == NULL)
  {
    return false;
  }

  taskENTER_CRITICAL();
  *data = s_data;
  taskEXIT_CRITICAL();

  return (data->ready != 0U) && (data->ntc_valid != 0U);
}

float Sense_GetVbus_V(void)
{
  return s_data.vbus_v;
}

float Sense_GetTemp_C(void)
{
  return s_data.temp_c;
}

uint16_t Sense_GetRawNtc(void)
{
  return s_data.raw_ntc;
}

uint16_t Sense_GetRawVbus(void)
{
  return s_data.raw_vbus;
}
