#ifndef ENCODER_TASK_H
#define ENCODER_TASK_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include "Motor_Config.h"

#define ENC_SAMPLE_RATE_HZ 10000U
#define ENC_PERIOD_MS 1U
#define ENC_SPEED_PERIOD_MS 10U
// 10 kHz 原始角每 5 帧生成一次低延迟测速结果，更新率 2 kHz，时间窗 0.5 ms。
#define ENC_FAST_SPEED_SAMPLES 5U
#define ENC_RPM_SIGN (-1) // 本装配开环正转时，原始机械角减小
#define ENC_MAX_AGE_MS 2U // ADC 中断和任务共用的角度最大允许年龄

// 当前确认的固定电角度偏置。每次 enc foccal 仍测量并报告本次偏置，
// 但实际角度换算固定使用此值，避免上电吸合重复性改变控制坐标系。
#define ENCODER_FOC_INITIAL_OFFSET_DEG 291.1f

// 三点中值之后的一阶低通时间常数，单位为 ms。
#define ENC_ANGLE_FILTER_TAU_MS 2.0f
#define ENC_SPEED_FILTER_TAU_MS 20.0f

// 角度由 TIM7 触发的 10 kHz SPI DMA 连续采样，任务每 1 ms 更新显示和测速，电流环空闲时每秒读诊断寄存器
typedef struct
{
  float angle_display_deg; // 圆周中值与低通后的机械角度，仅用于显示，[0, 360) 度
  float angle_raw_deg;     // 最近一次 CRC 正确帧的原始机械角度，10 kHz 更新，供控制算法使用，[0, 360) 度
  float rpm;               // 三点中值与低通后的机械转速，正转时为正
  float rpm_raw;           // 当前 10 ms 窗口按实际经过时间计算的原始机械转速，正转时为正
  float rpm_fast;          // 每 5 个间隔按实测时间计算，约 0.5 ms，用于超速监视和对照
  uint32_t angle21;        // 与 sample_cycles 同一帧的原始角，单位为编码器计数
  uint32_t sample_cycles;  // SPI 发起时间，使用无符号差处理 DWT 回绕
  uint32_t sample_gaps;    // 两个有效角度帧起点相距超过 1.5 个标称周期的累计次数
  uint32_t fast_resets;    // 因坏帧或采样中断重建快速测速基准的累计次数
  uint32_t rpm_fast_count; // rpm_fast 已发布次数，用于速度环检查测速是否持续更新
  uint32_t crc_errors;
  uint32_t spi_errors;
  uint32_t sample_ms;      // 最近一次 CRC 正确帧的 HAL 毫秒时间戳
  uint32_t sample_count;   // 上电以来 CRC 正确帧累计数
  float sample_rate_hz;    // 最近 1 s 内 CRC 正确帧的实测采样率，单位 Hz
  uint8_t status;
  uint8_t cal_status;
  uint8_t reg00e;
  uint8_t reg113;
  uint8_t valid;           // 本次采样通信、CRC 和芯片状态均正常
  uint8_t fast_valid;      // 重建基准后收齐一个完整窗口才置位
  uint8_t diagnostics_valid;
} Encoder_Data_t;

/* 编码器标定后供 FOC 使用的参数。direction 表示编码器机械角增加时，
 * 当前 PWM 电角度定义应增加还是减少。offset 的单位是电角度。 */
typedef struct
{
  int8_t direction;
  float electrical_offset_deg;          // 实际用于电角度换算的偏置，单位电角度
  float measured_offset_deg;            // 本次多位置标定得到的偏置平均值，单位电角度
  float align_mechanical_deg;           // 与平均偏置等效的机械角，仅用于记录
  uint8_t valid;
} Encoder_FocCalibration_t;

// 初始化 DMA 采样回调并启动 10 kHz 定时器，必须在调度器启动前调用一次
void Encoder_Init(void);
void Encoder_Task(void *argument);

// 仅在任务上下文调用。data 为 NULL 时返回 false。
// data 非 NULL 时总会复制完整快照，便于读取错误计数和有效性标志。
// 返回值对应 valid，表示本次角度采样通过通信、CRC 和芯片状态检查。
// 诊断寄存器的有效性由 diagnostics_valid 单独表示。
// angle_raw_deg 在 CRC 正确时更新；angle_display_deg 只在 valid 为 1 时更新。
bool Encoder_GetData(Encoder_Data_t *data);

// 仅速度试验调用。返回上次读取以来绝对值最大的短窗转速（保留符号），并开始新窗口。
bool Encoder_TakeSpeedSample(Encoder_Data_t *data, float *peak_fast_rpm);

// 单字段接口。角度接口明确区分用途：
// Encoder_GetAngleRawDeg()     最近一次 CRC 正确帧的未滤波原始角，供 FOC 等控制算法使用
// Encoder_GetAngleDisplayDeg() 中值与低通后的显示角度，仅用于观测显示
// Encoder_GetRpm()             滤波后的机械转速，正转（开环相序方向）时为正
float Encoder_GetAngleRawDeg(void);
float Encoder_GetAngleDisplayDeg(void);
float Encoder_GetRpm(void);
uint8_t Encoder_GetStatus(void);
uint8_t Encoder_GetCalStatus(void);
uint8_t Encoder_GetReg00E(void);
uint8_t Encoder_GetReg113(void);
uint32_t Encoder_GetCrcErrors(void);
uint32_t Encoder_GetSpiErrors(void);

// 标定成功后记录实测偏置供诊断，实际控制使用 ENCODER_FOC_INITIAL_OFFSET_DEG。
// 每次上电仍需标定确认方向有效，实测偏置不会覆盖用户确认的固定值。
void Encoder_SetFocCalibration(int8_t direction, float measured_offset_deg,
                               float align_mechanical_deg);
bool Encoder_GetFocCalibration(Encoder_FocCalibration_t *calibration);

/* 按当前标定参数把机械角转换为 [0, 360) 度的电角度。未标定时返回 NaN。 */
float Encoder_GetElectricalAngleDeg(float mechanical_angle_deg);

// 供最高优先级 ADC 电流环中断使用的快速接口，直接返回未回绕的电角度弧度。
// 通信状态无效、偏置无效或结果非有限值时返回 0，不调用任何 FreeRTOS API。
uint8_t Encoder_GetElectricalAngleRadFast(float *electrical_rad);

#ifdef __cplusplus
}
#endif

#endif // ENCODER_TASK_H
