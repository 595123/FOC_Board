#ifndef CURRENT_SENSE_H
#define CURRENT_SENSE_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

// ADC1 注入组三相电流采样，运行时由 TIM1 OC4REF 经 TRGO 每周期触发一次。
// 相序：rank1=PA0(A 相)，rank2=PA1(B 相)，rank3=PB0(C 相)。
// 电流正方向为半桥流入电机绕组，此时低侧分流电流向上，SOx 高于零点。
#define CURRENT_SENSE_PHASES        3U
#define CURRENT_SENSE_ADC_MAX       4095.0f
#define CURRENT_SENSE_VREF_V        3.3f
#define CURRENT_SENSE_V_PER_A       (0.01f * 40.0f) // 10 mΩ 采样电阻，CSA 增益 40 V/V
#define CURRENT_SENSE_ZERO_V        1.65f
#define CURRENT_SENSE_CAL_SAMPLES   128U
#define CURRENT_SENSE_ZERO_TOL_V    0.15f
#define CURRENT_SENSE_SPREAD_TOL_V  0.03f
#define CURRENT_SENSE_CAL_TIMEOUT_MS 15U

// 启动复检全程零占空比。100 + 128 个序列约 11.4 ms，另留首帧和任务轮询余量。
// 调整 PWM 频率、采样数或轮询周期时需一起复核 CURRENT_SENSE_CAL_TIMEOUT_MS。
#define CURRENT_ZERO_SETTLE_SAMPLES 100U // 首帧后再等 5 ms，仅做保护，不参与平均
/* 偶发噪声导致 UNSTABLE 时最多重新采集两次。重试仍使用原判据，
 * RANGE、SHIFT、TIMEOUT、MOVING 等结果不会被重试或放宽。 */
#define CURRENT_ZERO_RETRY_MAX       2U
// 以下为上板调试初值，单位均为 ADC 码（约 2.015 mA/码），与过流阈值无关。
#define CURRENT_ZERO_MAX_SPAN       48U  // 每相窗口内的峰峰值
#define CURRENT_ZERO_MAX_DRIFT       6U  // 前后两半窗口的均值差
#define CURRENT_ZERO_MAX_SHIFT      20U  // 相对本次上电首个合格零点的最大偏移

typedef enum
{
  CURRENT_SENSE_CAL_NONE = 0,
  CURRENT_SENSE_CAL_OK,
  CURRENT_SENSE_CAL_NO_ADC,
  CURRENT_SENSE_CAL_TIMEOUT,
  CURRENT_SENSE_CAL_RANGE,
  CURRENT_SENSE_CAL_SPREAD,
  CURRENT_SENSE_CAL_FAULT,
  CURRENT_SENSE_CAL_BUSY,
  CURRENT_SENSE_CAL_ENCODER,
  CURRENT_SENSE_CAL_MOVING,
  CURRENT_SENSE_CAL_UNSTABLE,
  CURRENT_SENSE_CAL_SHIFT
} Current_Sense_CalResult_t;

typedef struct
{
  float current_a[3];      // A 相、B 相、C 相电流，单位 A，正方向流入电机
  float offset_v[3];       // 三路 CSA 零点电压，单位 V
  uint16_t raw[3];         // 最近一次 ADC 原始码
  uint16_t offset_raw[3];  // 零点平均值的整数显示版本
  uint16_t trigger_cnt;    // 本次触发设定值 CCR4，上数比较
  uint16_t callback_cnt;   // JEOS 回调读到的 CNT，含三路转换和中断延迟
  uint8_t counting_down;   // 回调读 CNT 时的方向，1 为下数
  uint8_t valid;           // 本轮 PWM 启动后已有新鲜的校准样本
  uint32_t sample_ms;      // 最近一次有效序列的 HAL 毫秒时间戳
  uint32_t sample_count;   // 累计接收的三相序列数，丢弃重启首帧
  uint32_t cal_attempts;   // 上电以来 ADC 零点采集次数，含每次启动复检
  uint8_t adc_ready;       // ADC1 校准并启动注入组
  uint8_t calibrated;      // 最近一次校零通过，正常停机后仍保留
  uint8_t cal_result;      // Current_Sense_CalResult_t
} Current_Sense_Data_t;

// 调度器启动前调用一次，完成 ADC1 校准并启动注入组中断。
// 返回 1 表示 ADC1 已就绪，0 表示校准或启动失败。
uint8_t Current_Sense_Init(void);

// 复制完整快照。零点通过且有本轮运行的新样本才返回 true。
bool Current_Sense_GetData(Current_Sense_Data_t *data);

uint8_t Current_Sense_IsAdcReady(void);
uint8_t Current_Sense_IsReady(void);

// PWM 关闭后立即撤销样本有效性，保留原始码与零点用于诊断。
void Current_Sense_Invalidate(void);

// startup=false 供调度器启动前的上电校准使用，调用方确保转子静止。
// startup=true 供电机任务复检使用。调用方监测转子，首帧后增加静置段。
// 两种模式都要求三相零占空比，采集期间不发布电流，仍逐帧检查过流。
void Current_Sense_CalibrationStart(bool startup);
// 非阻塞。BUSY 时继续等待，只有通过所有检查后才一起提交三个零点。
uint8_t Current_Sense_CalibrationPoll(void);
uint8_t Current_Sense_CalibrationResult(void);

// 中止采集，保留上次合格零点用于诊断和保护。
void Current_Sense_CalibrationAbort(uint8_t reason);
const char *Current_Sense_CalResultStr(uint8_t result);

#ifdef __cplusplus
}
#endif

#endif // CURRENT_SENSE_H
