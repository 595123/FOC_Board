// 速度试验只在电机任务中运行。每拍先读反馈，再下发新给定，运行中不打印。
#include "Foc_SpeedTest.h"
#include "Encoder_Task.h"
#include "MT6835.h"
#include "Foc_Current.h"
#include "Motor_Runtime.h"
#include "Motor_Pwm.h"
#include "motor_openloop.h"
#include "DeBug_Uart.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>

_Static_assert(configTICK_RATE_HZ == 1000U, "速度试验要求 1 ms 节拍");
_Static_assert(FOC_SPEED_IQ_LIMIT_A > 0.0f && FOC_SPEED_IQ_LIMIT_A <= FOC_CURRENT_REF_LIMIT_A,
               "外环限幅不得超过内环给定上限");
_Static_assert(FOC_SPEED_TEST_RAMP_MS && FOC_SPEED_TEST_HOLD_MS && FOC_SPEED_TEST_ZERO_MS,
               "试验各阶段时长必须为正");

#if FOC_SPEED_TRACE_ENABLE
// 记录初始绝对角和逐拍增量即可还原每个原始角。电流量化仅影响导出，不回写 PI。
typedef struct
{
  int16_t delta;
  uint16_t dt_us;
  int16_t fast_crpm;
  int16_t ref_10ua;
  int16_t iq_100ua;
} TraceRow;

_Static_assert(sizeof(TraceRow) == 10U, "检查诊断 RAM 预算");
static TraceRow s_trace[FOC_SPEED_TEST_ACTIVE_MS];
static uint32_t s_initial_angle;
static const Foc_Speed_Config_t *s_config;
static volatile uint32_t s_count;
static volatile bool s_dump_requested;

static int16_t quantize(float value)
{
  if (value >= 32767.0f) { return INT16_MAX; }
  if (value <= -32768.0f) { return INT16_MIN; }
  return (int16_t)(value + (value >= 0.0f ? 0.5f : -0.5f));
}

static void record_sample(int32_t delta, uint32_t dt_us, float fast, const Foc_Speed_Data_t *speed)
{
  if (s_count >= FOC_SPEED_TEST_ACTIVE_MS) { return; }
  TraceRow *row = &s_trace[s_count];
  row->delta = (int16_t)delta;
  row->dt_us = (uint16_t)dt_us;
  row->fast_crpm = quantize(fast * 100.0f);
  // 未限幅时 I=IqRef-P，限幅时离线标记 I 不可由输出反推。保留实际下发的 IqRef。
  row->ref_10ua = quantize(speed->iq_ref_a * 100000.0f);
  row->iq_100ua = quantize(speed->iq_before_a * 10000.0f);
  s_count++;
}

static bool idle_for_trace(void)
{
  return ((g_ol_state == 0U) || (g_ol_state == 3U)) &&
         !Motor_Protection_Active() && !Dbg_VofaActive();
}
#endif

bool Foc_SpeedTest_RequestTrace(void)
{
#if FOC_SPEED_TRACE_ENABLE
  taskENTER_CRITICAL();
  bool accepted = idle_for_trace() && !s_dump_requested && (s_count != 0U);
  if (accepted) { s_dump_requested = true; }
  taskEXIT_CRITICAL();
  return accepted;
#else
  return false;
#endif
}

void Foc_SpeedTest_ServiceTrace(void)
{
#if FOC_SPEED_TRACE_ENABLE
  if (!s_dump_requested) { return; }
  taskENTER_CRITICAL();
  bool ready = idle_for_trace();
  uint32_t count = s_count;
  uint32_t initial = s_initial_angle;
  const Foc_Speed_Config_t *config = s_config;
  taskEXIT_CRITICAL();
  if (ready && count && config)
  {
    Dbg_Printf("SPDT begin mode=%s n=%lu a0=%lu sign=%d ramp=%u target_crpm=%d kp_n=%ld ki_n=%ld\r\n",
               config->name, (unsigned long)count, (unsigned long)initial, ENC_RPM_SIGN,
               (unsigned)FOC_SPEED_TEST_RAMP_MS, (int)(config->target_rpm * 100.0f + 0.5f),
               (long)(config->kp * 1.0e9f + 0.5f), (long)(config->ki * 1.0e9f + 0.5f));
    uint32_t i = 0U;
    for (; i < count; i++)
    {
      // 电机任务优先级更高。每次仅在临界区内取一行，绝不持锁等串口。
      taskENTER_CRITICAL();
      ready = idle_for_trace() && s_dump_requested;
      TraceRow row = s_trace[i];
      taskEXIT_CRITICAL();
      if (!ready) { break; }
      Dbg_Printf("SPDT %lu,%d,%u,%d,%d,%d\r\n", (unsigned long)(i + 1U),
                 (int)row.delta, (unsigned)row.dt_us, (int)row.fast_crpm,
                 (int)row.ref_10ua, (int)row.iq_100ua);
    }
    Dbg_Printf("SPDT %s n=%lu\r\n", (i == count) ? "end" : "abort", (unsigned long)i);
  }
  s_dump_requested = false;
#endif
}

static bool read_encoder(Encoder_Data_t *enc, float *peak)
{
  return Encoder_TakeSpeedSample(enc, peak) && enc->fast_valid &&
         ((uint32_t)(HAL_GetTick() - enc->sample_ms) <= ENC_MAX_AGE_MS) &&
         isfinite(enc->angle_raw_deg) && isfinite(enc->rpm_raw) && isfinite(enc->rpm_fast);
}

static void accumulate_hold(Foc_Speed_Test_Stats_t *s, float rpm, float fast, float ref)
{
  float error = s->target_rpm - rpm;
  float fast_error = s->target_rpm - fast;
  if (s->hold_samples == 0U)
  {
    s->hold_min_rpm = s->hold_max_rpm = rpm;
    s->fast_min_rpm = s->fast_max_rpm = fast;
    s->iq_ref_min_a = s->iq_ref_max_a = ref;
  }
  s->hold_min_rpm = fminf(s->hold_min_rpm, rpm);
  s->hold_max_rpm = fmaxf(s->hold_max_rpm, rpm);
  s->fast_min_rpm = fminf(s->fast_min_rpm, fast);
  s->fast_max_rpm = fmaxf(s->fast_max_rpm, fast);
  s->iq_ref_min_a = fminf(s->iq_ref_min_a, ref);
  s->iq_ref_max_a = fmaxf(s->iq_ref_max_a, ref);
  s->hold_mean_rpm += rpm;
  s->hold_rms_error_rpm += error * error;
  s->fast_rms_error_rpm += fast_error * fast_error;
  s->iq_ref_mean_a += ref;
  s->hold_samples++;
}

Foc_Test_Result_t Foc_SpeedTest_Run(const Foc_Speed_Config_t *config, Foc_Speed_Test_Stats_t *s)
{
  const uint32_t total_ms = FOC_SPEED_TEST_ACTIVE_MS + FOC_SPEED_TEST_ZERO_MS;
  Foc_Test_Result_t result = FOC_TEST_RESULT_OK;
  Encoder_Data_t enc = {0};
  Foc_Current_Data_t foc = {0};
  Foc_Speed_Data_t speed = {0};

  if (!s || !config) { return FOC_TEST_RESULT_START_FAILED; }
  *s = (Foc_Speed_Test_Stats_t){.target_rpm = config->target_rpm, .rise_ms = UINT32_MAX};
#if FOC_SPEED_TRACE_ENABLE
  s_dump_requested = false;
  s_count = 0U;
  s_config = config;
#endif
  Motor_StartResult_t started = Motor_Runtime_Start();
  if (started == MOTOR_START_CANCELLED) { return FOC_TEST_RESULT_CANCELLED; }
  if (started != MOTOR_START_READY)
  {
    return (started == MOTOR_START_BLOCKED && !Motor_Protection_Active()) ?
           FOC_TEST_RESULT_PROTECTION : FOC_TEST_RESULT_START_FAILED;
  }
  // 第一次取样清掉试验之前的峰值，仍检查当前两种速度。
  float fast_peak;
  if (!read_encoder(&enc, &fast_peak)) { return FOC_TEST_RESULT_ENCODER_FAILED; }
  if ((fabsf(enc.rpm_fast) > FOC_SPEED_TEST_MAX_RPM) ||
      (fabsf(enc.rpm_raw) > FOC_SPEED_TEST_MAX_RPM))
  {
    s->exit_fast_rpm = enc.rpm_fast;
    s->exit_raw_rpm = enc.rpm_raw;
    return FOC_TEST_RESULT_OVERSPEED;
  }
  if (!Foc_Current_Start(0.0f, 0.0f)) { return FOC_TEST_RESULT_START_FAILED; }

  // 启动时先留一整拍零给定。首拍不再以 dt=0 跳过 PI 却照常累计 n。
  uint32_t last_angle = enc.angle21;
  uint32_t last_cycles = enc.sample_cycles;
  uint32_t last_fast = enc.rpm_fast_count;
  uint32_t last_current = 0U;
  uint32_t gaps0 = enc.sample_gaps;
  uint32_t crc0 = enc.crc_errors, spi0 = enc.spi_errors, reset0 = enc.fast_resets;
#if FOC_SPEED_TRACE_ENABLE
  s_initial_angle = last_angle;
#endif
  Foc_Speed_Begin(config);
  TickType_t next = xTaskGetTickCount();
  for (uint32_t elapsed = 0U; elapsed < total_ms; elapsed++)
  {
    (void)xTaskDelayUntil(&next, pdMS_TO_TICKS(1U));
    s->elapsed_ms = elapsed;
    if (!Motor_Runtime_CheckAbort())
    {
      result = Motor_Protection_Active() ? FOC_TEST_RESULT_CANCELLED : FOC_TEST_RESULT_PROTECTION;
      break;
    }
    bool valid = read_encoder(&enc, &fast_peak);
    s->sample_gaps = enc.sample_gaps - gaps0;
    if (fabsf(fast_peak) > fabsf(s->fast_peak_rpm)) { s->fast_peak_rpm = fast_peak; }
    s->crc_errors = enc.crc_errors - crc0;
    s->spi_errors = enc.spi_errors - spi0;
    s->fast_resets = enc.fast_resets - reset0;
    if (!valid || s->fast_resets || (enc.rpm_fast_count == last_fast))
    {
      result = FOC_TEST_RESULT_ENCODER_FAILED;
      break;
    }
    uint32_t cycles = enc.sample_cycles - last_cycles;
    int32_t delta = MT6835_DeltaCounts(enc.angle21, last_angle);
    last_cycles = enc.sample_cycles;
    last_angle = enc.angle21;
    last_fast = enc.rpm_fast_count;
    float dt_s = (float)cycles / (float)SystemCoreClock;
    uint32_t dt_us = (uint32_t)(dt_s * 1000000.0f + 0.5f);
    if (!elapsed || (dt_us < s->min_dt_us)) { s->min_dt_us = dt_us; }
    if (dt_us > s->max_dt_us) { s->max_dt_us = dt_us; }
    // 错过节拍不得连续补跑 PI。差分和积分均使用 SPI 发起时间，允许一帧量级的抖动。
    if ((xTaskGetTickCount() != next) || (cycles < SystemCoreClock / 2000U) ||
        (cycles > 3U * (SystemCoreClock / 2000U)))
    {
      result = FOC_TEST_RESULT_TIMING;
      break;
    }
    float rpm = (float)(ENC_RPM_SIGN * delta) * (60.0f / (float)MT6835_ANGLE_MAX) / dt_s;
    s->exit_rpm = rpm;
    s->exit_raw_rpm = enc.rpm_raw;
    s->exit_fast_rpm = fast_peak;
    if ((fabsf(fast_peak) > FOC_SPEED_TEST_MAX_RPM) ||
        (fabsf(enc.rpm_raw) > FOC_SPEED_TEST_MAX_RPM) ||
        (fabsf(rpm) > FOC_SPEED_TEST_MAX_RPM))
    {
      result = FOC_TEST_RESULT_OVERSPEED;
      break;
    }
    if (!Foc_Current_GetData(&foc) || (foc.sample_count == last_current) || !isfinite(foc.iq))
    {
      result = FOC_TEST_RESULT_PROTECTION;
      break;
    }
    last_current = foc.sample_count;
    if (rpm > s->peak_rpm) { s->peak_rpm = rpm; }

    float iq_ref = 0.0f;
    if (elapsed < FOC_SPEED_TEST_ACTIVE_MS)
    {
      float target = config->target_rpm;
      if (elapsed < FOC_SPEED_TEST_RAMP_MS)
      {
        target *= (float)(elapsed + 1U) / (float)FOC_SPEED_TEST_RAMP_MS;
      }
      iq_ref = Foc_Speed_Update(target, rpm, dt_s, foc.iq, foc.sample_count);
      if ((s->rise_ms == UINT32_MAX) && (rpm >= 0.9f * config->target_rpm))
      {
        s->rise_ms = elapsed;
      }
    }
    else if (elapsed == FOC_SPEED_TEST_ACTIVE_MS)
    {
      Foc_Speed_Disable();
    }
    if (!isfinite(iq_ref) || !Foc_Current_SetReference(0.0f, iq_ref))
    {
      result = FOC_TEST_RESULT_START_FAILED;
      break;
    }
    if (elapsed < FOC_SPEED_TEST_ACTIVE_MS)
    {
      Foc_Speed_GetData(&speed);
#if FOC_SPEED_TRACE_ENABLE
      record_sample(delta, dt_us, enc.rpm_fast, &speed);
#endif
      if (elapsed >= FOC_SPEED_TEST_RAMP_MS) { accumulate_hold(s, rpm, enc.rpm_fast, iq_ref); }
    }
  }
  if (result == FOC_TEST_RESULT_OK)
  {
    (void)xTaskDelayUntil(&next, pdMS_TO_TICKS(1U));
    s->elapsed_ms = total_ms;
  }
  Foc_Speed_Disable();
  Foc_Current_Stop();
  Motor_Pwm_WriteCompare(0U, 0U, 0U);
  (void)Foc_Current_GetData(&foc);
  s->peak_phase_a = foc.peak_phase_a;
  s->saturated_cycles = foc.saturated_cycles;
  s->isr_cycles_max = foc.isr_cycles_max;
  s->speed_limit_cycles = speed.limit_cycles;
  s->i_integral_end_a = speed.i_output_a;
  s->overshoot_rpm = fmaxf(0.0f, s->peak_rpm - s->target_rpm);
  if (s->hold_samples)
  {
    float count = (float)s->hold_samples;
    s->hold_mean_rpm /= count;
    s->hold_rms_error_rpm = sqrtf(s->hold_rms_error_rpm / count);
    s->fast_rms_error_rpm = sqrtf(s->fast_rms_error_rpm / count);
    s->iq_ref_mean_a /= count;
  }
  return result;
}
