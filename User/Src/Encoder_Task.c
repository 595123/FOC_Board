// 编码器任务负责采样、有效性检查、测速和数据发布，SPI 协议放在 MT6835.c
#include "Encoder_Task.h"
#include "MT6835.h"
#include "Foc_Current.h"
#include "Signal_filter.h"
#include "tim.h"
#include "main.h"
#include "stm32g4xx_hal.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>

#define ENC_DIAGNOSTIC_PERIOD_MS 1000U
#define ENC_MAX_SAMPLE_GAP_MS 20U

typedef struct
{
  Median3Filter_t median;
  TickType_t last_sample;
} Encoder_AngleFilter_t;

typedef struct
{
  uint32_t previous_angle;
  int32_t window_counts;
  TickType_t window_start;
  TickType_t last_sample;
  Median3Filter_t median;
  uint8_t have_previous;
  uint8_t filter_ready;
} Encoder_Speed_t;

static volatile Encoder_Data_t s_data;
static volatile Encoder_FocCalibration_t s_foc_calibration;
static volatile float s_fast_peak_rpm;
static uint32_t s_fast_previous_angle;
static uint32_t s_fast_start_cycles;
static uint8_t s_fast_have_previous;
static uint8_t s_fast_sample_count;

static void encoder_dma_sample(uint8_t transfer_ok, const MT6835_Sample_t *sample);
static void encoder_fast_speed_reset(void);
static void encoder_fast_speed_update(uint32_t angle, uint32_t cycles);
static void update_angle_display(Encoder_AngleFilter_t *filter, float raw_angle, TickType_t now, float *display_angle);
static void update_speed(Encoder_Speed_t *speed, uint32_t angle, TickType_t now, Encoder_Data_t *data);
static void read_diagnostics(void);

void Encoder_Init(void)
{
  if (MT6835_StartDmaStream(encoder_dma_sample) == 0U)
  {
    Error_Handler();
    return;
  }
  if (HAL_TIM_Base_Start_IT(&htim7) != HAL_OK)
  {
    Error_Handler();
  }
}

// 丢失通信、CRC 或传感器状态无效时丢弃窗口基准，恢复后的第一帧只重建基准。
static void encoder_fast_speed_reset(void)
{
  s_fast_have_previous = 0U;
  s_fast_sample_count = 0U;
  s_data.rpm_fast = 0.0f;
  s_data.fast_valid = 0U;
  s_data.fast_resets++;
}

// 取首尾真实 SPI 发起时间。寄存器访问跳过触发、ADC 抢占时，5 帧不一定等于 500 us。
static void encoder_fast_speed_update(uint32_t angle, uint32_t cycles)
{
  if (s_fast_have_previous != 0U)
  {
    if (++s_fast_sample_count < ENC_FAST_SPEED_SAMPLES) { return; }
    uint32_t elapsed = cycles - s_fast_start_cycles;
    if ((elapsed == 0U) || (elapsed > SystemCoreClock / 1000U))
    {
      encoder_fast_speed_reset();
    }
    else
    {
      int32_t delta = MT6835_DeltaCounts(angle, s_fast_previous_angle);
      s_data.rpm_fast = (float)(ENC_RPM_SIGN * delta) *
                        (60.0f / (float)MT6835_ANGLE_MAX) * (float)SystemCoreClock / (float)elapsed;
      // 外环频率低于快速测速频率。未被外环直接读到的半拍也要参与超速保护。
      if (fabsf(s_data.rpm_fast) > fabsf(s_fast_peak_rpm)) { s_fast_peak_rpm = s_data.rpm_fast; }
      s_data.rpm_fast_count++;
      s_data.fast_valid = 1U;
    }
  }
  s_fast_previous_angle = angle;
  s_fast_start_cycles = cycles;
  s_fast_have_previous = 1U;
  s_fast_sample_count = 0U;
}

static void encoder_dma_sample(uint8_t transfer_ok, const MT6835_Sample_t *sample)
{
  if ((transfer_ok == 0U) || (sample == NULL))
  {
    s_data.valid = 0U;
    s_data.spi_errors++;
    encoder_fast_speed_reset();
    return;
  }

  if (sample->crc_ok == 0U)
  {
    s_data.valid = 0U;
    s_data.crc_errors++;
    encoder_fast_speed_reset();
    return;
  }

  // 通信和 CRC 正确时更新原始角；状态位有效才认为本轮可用于控制。
  // ADC 优先级高于 DMA。角度、时间、状态必须一起生效，不能把报警帧配上上一帧的 valid。
  if ((s_data.valid != 0U) &&
      ((uint32_t)(sample->start_cycles - s_data.sample_cycles) >
       (3U * (SystemCoreClock / ENC_SAMPLE_RATE_HZ)) / 2U))
  {
    s_data.sample_gaps++;
  }
  float angle_deg = MT6835_AngleDeg(sample->angle21);
  uint32_t now = HAL_GetTick();
  uint32_t mask = __get_PRIMASK();
  __disable_irq();
  s_data.angle_raw_deg = angle_deg;
  s_data.angle21 = sample->angle21;
  s_data.sample_cycles = sample->start_cycles;
  s_data.status = sample->status;
  s_data.sample_ms = now;
  s_data.valid = (sample->status == 0U) ? 1U : 0U;
  __set_PRIMASK(mask);
  if (s_data.valid != 0U)
  {
    encoder_fast_speed_update(sample->angle21, sample->start_cycles);
  }
  else
  {
    encoder_fast_speed_reset();
  }
  s_data.sample_count++;
}

void Encoder_Task(void *argument)
{
  (void)argument;
  Encoder_Data_t data = {0};
  Encoder_Speed_t speed = {0};
  Encoder_AngleFilter_t angle_filter = {0};
  TickType_t next = xTaskGetTickCount();
  // 首轮立即读取诊断寄存器，随后按诊断周期更新。
  TickType_t last_diagnostic = next - pdMS_TO_TICKS(ENC_DIAGNOSTIC_PERIOD_MS);
  TickType_t last_rate_tick = next;
  uint32_t last_rate_count;

  // 采样率窗口从任务启动时的计数值开始，避免把启动阶段的数据计入第一个窗口。
  taskENTER_CRITICAL();
  last_rate_count = s_data.sample_count;
  taskEXIT_CRITICAL();

  while (1)
  {
    TickType_t now = xTaskGetTickCount();

    // 原始角、有效位和错误计数由 DMA 完成中断更新，这里取一次一致快照。
    taskENTER_CRITICAL();
    data = s_data;
    taskEXIT_CRITICAL();

    if (data.valid != 0U)
    {
      update_angle_display(&angle_filter, data.angle_raw_deg, now, &data.angle_display_deg);
      update_speed(&speed, data.angle21, now, &data);
    }
    else
    {
      // 断续采样时丢弃测速基准，下一次有效采样重新建立。
      speed.have_previous = 0U;
      angle_filter.median.initialized = 0U;
      data.rpm = 0.0f;
      data.rpm_raw = 0.0f;
    }

    // 仅发布任务侧计算的字段，原始角等字段由 DMA 中断持续更新。
    taskENTER_CRITICAL();
    s_data.angle_display_deg = data.angle_display_deg;
    s_data.rpm = data.rpm;
    s_data.rpm_raw = data.rpm_raw;
    taskEXIT_CRITICAL();

    if ((TickType_t)(now - last_diagnostic) >= pdMS_TO_TICKS(ENC_DIAGNOSTIC_PERIOD_MS))
    {
      TickType_t rate_elapsed = (TickType_t)(now - last_rate_tick);
      uint32_t count;

      taskENTER_CRITICAL();
      count = s_data.sample_count;
      taskEXIT_CRITICAL();

      if (rate_elapsed > 0U)
      {
        float rate = (float)(count - last_rate_count) * (float)configTICK_RATE_HZ /
                     (float)rate_elapsed;
        taskENTER_CRITICAL();
        s_data.sample_rate_hz = rate;
        taskEXIT_CRITICAL();
        last_rate_count = count;
        last_rate_tick = now;
      }

      // 闭环工作时保留连续角度流。芯片状态位仍逐帧检查，寄存器诊断在退出后恢复。
      if (!Foc_Current_IsActive()) { read_diagnostics(); }
      last_diagnostic = now;
    }

    // SPI 超时后从当前时刻安排下一次采样，避免连续补跑过期周期。
    now = xTaskGetTickCount();
    if ((TickType_t)(now - next) >= pdMS_TO_TICKS(ENC_PERIOD_MS))
    {
      next = now;
    }
    (void)xTaskDelayUntil(&next, pdMS_TO_TICKS(ENC_PERIOD_MS));
  }
}

static void update_angle_display(Encoder_AngleFilter_t *filter, float raw_angle, TickType_t now,
                                 float *display_angle)
{
  TickType_t elapsed = (TickType_t)(now - filter->last_sample);
  float median;

  if ((filter->median.initialized == 0U) ||
      (elapsed >= pdMS_TO_TICKS(ENC_MAX_SAMPLE_GAP_MS)))
  {
    filter->median.initialized = 0U;
    *display_angle = Filter_Median3AngleDeg(&filter->median, raw_angle);
  }
  else
  {
    float elapsed_ms = (float)elapsed * (1000.0f / (float)configTICK_RATE_HZ);
    median = Filter_Median3AngleDeg(&filter->median, raw_angle);
    *display_angle = Filter_LowPassAngleDeg(*display_angle, median, elapsed_ms, ENC_ANGLE_FILTER_TAU_MS);
  }

  filter->last_sample = now;
}

static void update_speed(Encoder_Speed_t *speed, uint32_t angle, TickType_t now, Encoder_Data_t *data)
{
  int32_t delta;
  TickType_t elapsed;

  // 丢失采样或间隔过长时重建测速窗口，下一次有效窗口重新建立滤波初值。
  if ((speed->have_previous == 0U) ||
      ((TickType_t)(now - speed->last_sample) >= pdMS_TO_TICKS(ENC_MAX_SAMPLE_GAP_MS)))
  {
    speed->previous_angle = angle;
    speed->window_counts = 0;
    speed->window_start = now;
    speed->last_sample = now;
    speed->have_previous = 1U;
    speed->median.initialized = 0U;
    speed->filter_ready = 0U;
    data->rpm_raw = 0.0f;
    data->rpm = 0.0f;
    return;
  }

  // 跨过 0 度时按最短方向修正增量，避免整圈跳变影响转速。
  delta = MT6835_DeltaCounts(angle, speed->previous_angle);
  speed->window_counts += delta;
  speed->previous_angle = angle;
  speed->last_sample = now;
  elapsed = (TickType_t)(now - speed->window_start);

  if (elapsed >= pdMS_TO_TICKS(ENC_SPEED_PERIOD_MS))
  {
    float median;
    float elapsed_ms = (float)elapsed * (1000.0f / (float)configTICK_RATE_HZ);

    // 原始角度的整数增量用于测速，角度显示滤波与测速分别维护状态。
    // 转速乘以方向符号，使开环正转方向对应正的 rpm 输出。
    data->rpm_raw = ENC_RPM_SIGN * (float)speed->window_counts *
                    (60.0f * (float)configTICK_RATE_HZ) /
                    ((float)MT6835_ANGLE_MAX * (float)elapsed);
    median = Filter_Median3(&speed->median, data->rpm_raw);
    if (speed->filter_ready == 0U)
    {
      data->rpm = median;
      speed->filter_ready = 1U;
    }
    else
    {
      data->rpm = Filter_LowPass(data->rpm, median, elapsed_ms, ENC_SPEED_FILTER_TAU_MS);
    }

    speed->window_counts = 0;
    speed->window_start = now;
  }
}

static void read_diagnostics(void)
{
  uint8_t reg00e = 0U;
  uint8_t reg113 = 0U;
  uint8_t valid = 1U;
  uint8_t have_reg00e = 0U;
  uint8_t have_reg113 = 0U;
  uint32_t spi_error_delta = 0U;

  // 两个寄存器分别尝试读取，单次失败保留对应旧值并记录 SPI 错误。
  if (MT6835_ReadReg(MT6835_REG_CAL_FREQ, &reg00e) != 0U)
  {
    have_reg00e = 1U;
  }
  else
  {
    spi_error_delta++;
    valid = 0U;
  }

  if (MT6835_ReadReg(MT6835_REG_CAL_STATUS, &reg113) != 0U)
  {
    have_reg113 = 1U;
  }
  else
  {
    spi_error_delta++;
    valid = 0U;
  }

  taskENTER_CRITICAL();
  if (have_reg00e != 0U)
  {
    s_data.reg00e = reg00e;
  }
  if (have_reg113 != 0U)
  {
    s_data.reg113 = reg113;
    s_data.cal_status = (reg113 >> MT6835_CAL_STATUS_SHIFT) & 0x03U;
  }
  s_data.diagnostics_valid = valid;
  s_data.spi_errors += spi_error_delta;
  taskEXIT_CRITICAL();
}

bool Encoder_GetData(Encoder_Data_t *data)
{
  if (data == NULL)
  {
    return false;
  }

  taskENTER_CRITICAL();
  *data = s_data;
  taskEXIT_CRITICAL();

  return data->valid != 0U;
}

bool Encoder_TakeSpeedSample(Encoder_Data_t *data, float *peak_fast_rpm)
{
  if (!data || !peak_fast_rpm) { return false; }
  taskENTER_CRITICAL();
  *data = s_data;
  *peak_fast_rpm = s_fast_peak_rpm;
  s_fast_peak_rpm = 0.0f;
  taskEXIT_CRITICAL();
  return data->valid != 0U;
}

float Encoder_GetAngleRawDeg(void)
{
  return s_data.angle_raw_deg;
}

float Encoder_GetAngleDisplayDeg(void)
{
  return s_data.angle_display_deg;
}

float Encoder_GetRpm(void)
{
  return s_data.rpm;
}

uint8_t Encoder_GetStatus(void)
{
  return s_data.status;
}

uint8_t Encoder_GetCalStatus(void)
{
  return s_data.cal_status;
}

uint8_t Encoder_GetReg00E(void)
{
  return s_data.reg00e;
}

uint8_t Encoder_GetReg113(void)
{
  return s_data.reg113;
}

uint32_t Encoder_GetCrcErrors(void)
{
  return s_data.crc_errors;
}

uint32_t Encoder_GetSpiErrors(void)
{
  return s_data.spi_errors;
}

void Encoder_SetFocCalibration(int8_t direction, float measured_offset_deg,
                               float align_mechanical_deg)
{
  taskENTER_CRITICAL();
  s_foc_calibration.direction = direction;
  // 用户确认的固定中心值用于实际控制，避免每次上电因吸合重复性而改变
  // FOC 坐标系。多位置标定结果仍保留在 measured_offset_deg 供日志对照。
  s_foc_calibration.electrical_offset_deg = ENCODER_FOC_INITIAL_OFFSET_DEG;
  s_foc_calibration.measured_offset_deg = measured_offset_deg;
  s_foc_calibration.align_mechanical_deg = align_mechanical_deg;
  s_foc_calibration.valid = ((direction == 1 || direction == -1) &&
                             isfinite(measured_offset_deg) && isfinite(align_mechanical_deg)) ? 1U : 0U;
  taskEXIT_CRITICAL();
}

bool Encoder_GetFocCalibration(Encoder_FocCalibration_t *calibration)
{
  if (calibration == NULL)
  {
    return false;
  }

  taskENTER_CRITICAL();
  *calibration = s_foc_calibration;
  taskEXIT_CRITICAL();
  return calibration->valid != 0U;
}

float Encoder_GetElectricalAngleDeg(float mechanical_angle_deg)
{
  Encoder_FocCalibration_t calibration;
  float angle;

  if (!Encoder_GetFocCalibration(&calibration))
  {
    return NAN;
  }

  angle = ((float)calibration.direction * (float)MOTOR_POLE_PAIRS * mechanical_angle_deg) +
          calibration.electrical_offset_deg;
  angle = fmodf(angle, 360.0f);
  if (angle < 0.0f)
  {
    angle += 360.0f;
  }
  return angle;
}

uint8_t Encoder_GetElectricalAngleRadFast(float *electrical_rad)
{
  uint32_t primask;
  uint8_t valid;
  int8_t direction;
  float offset;
  float mechanical;
  uint32_t sample_ms;
  float angle;

  if (electrical_rad == NULL)
  {
    return 0U;
  }

  // ADC 电流环中断优先级高于 SPI/DMA 中断；PRIMASK 仍保证任务上下文调用时快照一致。
  primask = __get_PRIMASK();
  __disable_irq();
  valid = ((s_data.valid != 0U) && (s_foc_calibration.valid != 0U) &&
           ((s_foc_calibration.direction == 1) || (s_foc_calibration.direction == -1))) ? 1U : 0U;
  direction = s_foc_calibration.direction;
  offset = s_foc_calibration.electrical_offset_deg;
  mechanical = s_data.angle_raw_deg;
  sample_ms = s_data.sample_ms;
  __set_PRIMASK(primask);

  if ((valid == 0U) || ((uint32_t)(HAL_GetTick() - sample_ms) > ENC_MAX_AGE_MS) ||
      !isfinite(mechanical) || !isfinite(offset))
  {
    return 0U;
  }
  // 电流环只使用 sin/cos，无需先回绕；保留连续角度以便以后做速度前馈。
  angle = ((float)direction * (float)MOTOR_POLE_PAIRS * mechanical + offset) *
          (3.14159265358979323846f / 180.0f);
  if (!isfinite(angle))
  {
    return 0U;
  }
  *electrical_rad = angle;
  return 1U;
}
