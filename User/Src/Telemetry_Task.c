#include "Telemetry_Task.h"
#include "DeBug_Uart.h"
#include "Sense_Task.h"
#include "Encoder_Task.h"
#include "Current_Sense.h"
#include "Foc_Current.h"
#include "Foc_SpeedTest.h"
#include "Motor_Protection.h"
#include "DRV8323.h"
#include "MT6835.h"
#include "motor_openloop.h"
#include "Key_Task.h"
#include "vTaskCreate.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdio.h>

// 上电默认静默；TEL_AUTO_START=1 时按实际编译的数据块全部开启。
static volatile uint8_t s_print_mask = (TEL_AUTO_START != 0) ? TEL_SUPPORT_MASK : 0U;

#if (TEL_ENABLE_SENSE != 0)
static void print_sense(void);
#endif
#if (TEL_ENABLE_ENCODER != 0)
static void print_encoder(void);
#endif
#if (TEL_ENABLE_CURRENT != 0)
static void print_current(void);
static void print_vofa(uint32_t skipped);
#endif
#if (TEL_ENABLE_FOC != 0)
static void print_foc(void);
#endif
#if (TEL_ENABLE_SPEED != 0)
static void print_speed(void);
#endif
#if (TEL_ENABLE_RTOS != 0)
static void print_rtos(void);
#endif

static Telemetry_VofaStats_t s_vofa_stats;

Telemetry_VofaStats_t Telemetry_GetVofaStats(void)
{
  taskENTER_CRITICAL();
  Telemetry_VofaStats_t snapshot = s_vofa_stats;
  taskEXIT_CRITICAL();
  return snapshot;
}

// 普通模式下长 CUR 在 230400 约占 6 ms，把三种低速帧错开到不同的 10 ms 时隙。
// 如调度超时，跳过错过的时隙，不连续补发旧帧。
static void print_diagnostics(uint8_t mask, uint32_t slot)
{
#if (TEL_ENABLE_FOC != 0)
  if (mask & TEL_FLAG_FOC) { print_foc(); }
#endif
#if (TEL_ENABLE_SPEED != 0)
  if (mask & TEL_FLAG_SPEED) { print_speed(); }
#endif
#if (TEL_ENABLE_CURRENT != 0)
  if (mask & TEL_FLAG_CURRENT) { print_current(); }
#endif
#if (TEL_ENABLE_SENSE != 0)
  if (slot == 0U && (mask & TEL_FLAG_SENSE)) { print_sense(); }
#endif
#if (TEL_ENABLE_ENCODER != 0)
  if (slot == 3U && (mask & TEL_FLAG_ENCODER)) { print_encoder(); }
#endif
#if (TEL_ENABLE_RTOS != 0)
  if (slot == 6U && (mask & TEL_FLAG_RTOS)) { print_rtos(); }
#endif
}

_Static_assert(configTICK_RATE_HZ == 1000U, "VOFA timing requires a 1 ms FreeRTOS tick");
_Static_assert(TEL_PERIOD_MS == 10U * TEL_CURRENT_PERIOD_MS, "diagnostics use ten time slots");

void Telemetry_Task(void *argument)
{
  (void)argument;
  TickType_t next = xTaskGetTickCount();
  uint32_t slot = 0U;
  bool was_vofa = false;

  for (;;)
  {
    bool vofa = Dbg_VofaActive();
    TickType_t period = pdMS_TO_TICKS(vofa ? TEL_VOFA_PERIOD_MS : TEL_CURRENT_PERIOD_MS);
    if (vofa != was_vofa)
    {
      // 两种模式互斥，普通通道的开关保留到退出波形模式后恢复。
      next = xTaskGetTickCount();
      slot = 0U;
      if (vofa) { s_vofa_stats = (Telemetry_VofaStats_t){0}; }
      was_vofa = vofa;
    }

    TickType_t now = xTaskGetTickCount();
    TickType_t skipped = (TickType_t)(now - next) / period;
    next += skipped * period;
    if (vofa)
    {
#if (TEL_ENABLE_CURRENT != 0)
      print_vofa(skipped);
#endif
    }
    else
    {
      Foc_SpeedTest_ServiceTrace();
      slot = (slot + skipped) % 10U;
      print_diagnostics(s_print_mask, slot);
      slot = (slot + 1U) % 10U;
    }
    // 等到下一个绝对时刻，DMA 发送时间已包含在本周期内。
    (void)xTaskDelayUntil(&next, period);
  }
}

uint8_t Telemetry_GetMask(void)
{
  return s_print_mask;
}

void Telemetry_SetMask(uint8_t mask)
{
  s_print_mask = (uint8_t)(mask & TEL_SUPPORT_MASK);
}

#if (TEL_ENABLE_SENSE != 0)
static void print_sense(void)
{
  bool sense_ok;
  Sense_Data_t data;
  char voltage[DBG_VALUE_SIZE] = "--";
  char temperature[DBG_VALUE_SIZE] = "--";

  sense_ok = Sense_GetData(&data);
  // ADC 就绪后可以显示母线电压，温度还需要 NTC 数据有效。
  if (data.ready != 0U)
  {
    Dbg_FormatFixed(voltage, sizeof(voltage), data.vbus_v, 2U);
  }
  if (sense_ok)
  {
    Dbg_FormatFixed(temperature, sizeof(temperature), data.temp_c, 1U);
  }

  Dbg_Printf("VS=%s T=%s ntc=%u vb=%u adc_ok=%u ntc_ok=%u err=%lu board=%s trip=%s\r\n",
             voltage, temperature, (unsigned)data.raw_ntc, (unsigned)data.raw_vbus,
             (unsigned)data.ready, (unsigned)data.ntc_valid, (unsigned long)data.errors,
             Motor_Protection_Name(Motor_Protection_BoardStatus()),
             Motor_Protection_Name(Motor_Protection_Fault()));
}
#endif

#if (TEL_ENABLE_ENCODER != 0)
static void print_encoder(void)
{
  Encoder_Data_t data;
  char angle_display[DBG_VALUE_SIZE] = "--";
  char angle_raw[DBG_VALUE_SIZE] = "--";
  char rpm[DBG_VALUE_SIZE] = "--";
  char rate[DBG_VALUE_SIZE] = "--";

  // 无效采样显示占位符，同时保留状态寄存器和错误计数供排查。
  if (Encoder_GetData(&data))
  {
    Dbg_FormatFixed(angle_display, sizeof(angle_display), data.angle_display_deg, 2U);
    Dbg_FormatFixed(angle_raw, sizeof(angle_raw), data.angle_raw_deg, 2U);
    Dbg_FormatFixed(rpm, sizeof(rpm), data.rpm, 1U);
  }
  // 采样率是独立诊断量，芯片状态报警时也显示最近一次实测结果。
  // 保留旧版 rate 的百分之一缩放，避免改变现有上位机的解析规则。
  Dbg_FormatFixed(rate, sizeof(rate), data.sample_rate_hz / 100.0f, 2U);

  // disp 为滤波后的显示角度，raw 为未滤波原始角度。
  Dbg_Printf("ENC disp=%s raw=%s st=%u(%s) cal=%u(%s) rE=%02X r113=%02X rpm=%s crc=%lu spi=%lu ok=%u reg_ok=%u rate=%s\r\n",
             angle_display, angle_raw, (unsigned)data.status, MT6835_StatusStr(data.status),
             (unsigned)data.cal_status, MT6835_CalStatusStr(data.cal_status),
             (unsigned)data.reg00e, (unsigned)data.reg113, rpm,
             (unsigned long)data.crc_errors, (unsigned long)data.spi_errors,
             (unsigned)data.valid, (unsigned)data.diagnostics_valid,
             rate);
}
#endif

#if (TEL_ENABLE_CURRENT != 0)
static void print_current(void)
{
  Current_Sense_Data_t data;
  char ia[DBG_VALUE_SIZE] = "--";
  char ib[DBG_VALUE_SIZE] = "--";
  char ic[DBG_VALUE_SIZE] = "--";
  char sum[DBG_VALUE_SIZE] = "--";

  // try 统计本次上电以来已开始的采集次数。复检期间 cal=BUSY、ok=0，
  // zero 仍显示上次合格值，只有收到新零点换算的有效样本后才打印电流。
  if (Current_Sense_GetData(&data))
  {
    Dbg_FormatFixed(ia, sizeof(ia), data.current_a[0], 3U);
    Dbg_FormatFixed(ib, sizeof(ib), data.current_a[1], 3U);
    Dbg_FormatFixed(ic, sizeof(ic), data.current_a[2], 3U);
    // 三相独立换算，求和后只做一次显示舍入。
    Dbg_FormatFixed(sum, sizeof(sum), data.current_a[0] + data.current_a[1] + data.current_a[2], 3U);
  }
  Dbg_Printf("CUR ia=%s ib=%s ic=%s raw=%u/%u/%u tc=%u zero=%u/%u/%u adc=%u cal=%s try=%lu flt=%lu sum=%s trig=%u dir=%c n=%lu ok=%u\r\n",
             ia, ib, ic,
             (unsigned)data.raw[0], (unsigned)data.raw[1], (unsigned)data.raw[2],
             (unsigned)data.callback_cnt,
             (unsigned)data.offset_raw[0], (unsigned)data.offset_raw[1], (unsigned)data.offset_raw[2],
             (unsigned)data.adc_ready, Current_Sense_CalResultStr(data.cal_result),
             (unsigned long)data.cal_attempts, (unsigned long)DRV8323_GetFaultCount(), sum,
             (unsigned)data.trigger_cnt, data.counting_down ? 'D' : 'U',
             (unsigned long)data.sample_count, (unsigned)data.valid);
}

// 波形模式没有 ok 列。停机、校零或失采时暂停，避免把旧码值和占位符送给 VOFA+。
// 与完整 CUR 共用同一个原子快照接口，ADC1 中断中不进行串口处理。
static void print_vofa(uint32_t skipped)
{
  Current_Sense_Data_t data;
  if (!Current_Sense_GetData(&data)) { return; }

  char ia[DBG_VALUE_SIZE], ib[DBG_VALUE_SIZE], ic[DBG_VALUE_SIZE], sum[DBG_VALUE_SIZE];
  Dbg_FormatFixed(ia, sizeof(ia), data.current_a[0], 3U);
  Dbg_FormatFixed(ib, sizeof(ib), data.current_a[1], 3U);
  Dbg_FormatFixed(ic, sizeof(ic), data.current_a[2], 3U);
  Dbg_FormatFixed(sum, sizeof(sum), data.current_a[0] + data.current_a[1] + data.current_a[2], 3U);

  // 保持原有七列顺序、安培单位和单个 LF。波形与文本分别校验当前发送模式。
  bool sent = Dbg_VofaPrintf("%s,%s,%s,%u,%u,%u,%s\n", ia, ib, ic,
                             (unsigned)data.raw[0], (unsigned)data.raw[1],
                             (unsigned)data.raw[2], sum);
  if (Dbg_VofaActive())
  {
    s_vofa_stats.missed += skipped;
    if (sent) { s_vofa_stats.sent++; }
    else { s_vofa_stats.failed++; }
  }
}
#endif

#if (TEL_ENABLE_FOC != 0)
static void print_foc(void)
{
  Foc_Current_Data_t data;
  char id[DBG_VALUE_SIZE], iq[DBG_VALUE_SIZE], id_ref[DBG_VALUE_SIZE], iq_ref[DBG_VALUE_SIZE];
  char vd[DBG_VALUE_SIZE], vq[DBG_VALUE_SIZE], peak[DBG_VALUE_SIZE];

  (void)Foc_Current_GetData(&data);
  Dbg_FormatFixed(id, sizeof(id), data.id, 3U);
  Dbg_FormatFixed(iq, sizeof(iq), data.iq, 3U);
  Dbg_FormatFixed(id_ref, sizeof(id_ref), data.id_ref, 3U);
  Dbg_FormatFixed(iq_ref, sizeof(iq_ref), data.iq_ref, 3U);
  Dbg_FormatFixed(vd, sizeof(vd), data.vd, 3U);
  Dbg_FormatFixed(vq, sizeof(vq), data.vq, 3U);
  Dbg_FormatFixed(peak, sizeof(peak), data.peak_phase_a, 3U);
  Dbg_Printf("FOC en=%u cnt=%lu id=%s iq=%s idref=%s iqref=%s vd=%s vq=%s peak=%s sat=%lu isr=%lu/%lu\r\n",
             (unsigned)data.enabled, (unsigned long)data.sample_count,
             id, iq, id_ref, iq_ref, vd, vq, peak,
             (unsigned long)data.saturated_cycles,
             (unsigned long)data.isr_cycles_last, (unsigned long)data.isr_cycles_max);
}
#endif

#if (TEL_ENABLE_SPEED != 0)
static void print_speed(void)
{
  Foc_Speed_Data_t speed;
  char target[DBG_VALUE_SIZE], feedback[DBG_VALUE_SIZE], error[DBG_VALUE_SIZE];
  char iq_ref[DBG_VALUE_SIZE], p_out[DBG_VALUE_SIZE], i_out[DBG_VALUE_SIZE];
  char iq_actual[DBG_VALUE_SIZE];

  Foc_Speed_GetData(&speed);
  Dbg_FormatFixed(target, sizeof(target), speed.target_rpm, 2U);
  Dbg_FormatFixed(feedback, sizeof(feedback), speed.feedback_rpm, 2U);
  Dbg_FormatFixed(error, sizeof(error), speed.error_rpm, 2U);
  Dbg_FormatFixed(iq_ref, sizeof(iq_ref), speed.iq_ref_a, 3U);
  Dbg_FormatFixed(p_out, sizeof(p_out), speed.p_output_a, 3U);
  Dbg_FormatFixed(i_out, sizeof(i_out), speed.i_output_a, 3U);
  Foc_Current_Data_t current;
  (void)Foc_Current_GetData(&current);
  Dbg_FormatFixed(iq_actual, sizeof(iq_actual), speed.enabled ? speed.iq_before_a : current.iq, 3U);
  Dbg_Printf("SPD en=%u n=%lu sp=%s rpm=%s err=%s iqref=%s p=%s i=%s iq=%s lim=%lu sat=%lu fc=%lu\r\n",
             (unsigned)speed.enabled, (unsigned long)speed.update_count,
             target, feedback, error, iq_ref, p_out, i_out, iq_actual,
             (unsigned long)speed.limit_cycles,
             (unsigned long)current.saturated_cycles,
             (unsigned long)(speed.enabled ? speed.current_count : current.sample_count));
}
#endif

#if (TEL_ENABLE_RTOS != 0)
static void print_rtos(void)
{
  char stacks[128] = {0};
  size_t used = 0U;
  uint32_t count = g_app_task_count;

  for (uint32_t index = 0U; (index < count) && (index < APP_TASK_MAX); index++)
  {
    size_t remaining = sizeof(stacks) - used;
    int length = snprintf(&stacks[used], remaining, " %s=%u",
                          g_app_tasks[index].name,
                          (unsigned)uxTaskGetStackHighWaterMark(g_app_tasks[index].handle));

    //snprintf 返回需要的长度，只有完整写入后才推进下一个位置
    if ((length < 0) || ((size_t)length >= remaining))
    {
      stacks[used] = '\0';
      break;
    }
    used += (size_t)length;
  }

  // 栈水位为任务历史最小剩余 StackType_t 数量，本工程每个单位为 4 字节
  Dbg_Printf("RTOS heap=%u key=%lu OL=%u/%u |%s\r\n",
             (unsigned)xPortGetFreeHeapSize(), (unsigned long)Key_GetPressCount(),
             (unsigned)g_ol_state, (unsigned)g_ol_faults, stacks);
}
#endif
