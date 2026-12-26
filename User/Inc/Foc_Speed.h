#ifndef FOC_SPEED_H
#define FOC_SPEED_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include "Motor_Config.h"

// 低速速度环参数。内环仍是 20 kHz dq 电流环，外环在电机任务中按 1 kHz 运行。
// 忽略摩擦和延迟时 Iq→机械角加速度为 Kt/J；换算为 rpm/s/A 后得到理想机械增益。
// Kp=目标带宽/理想机械增益，Ki=Kp×积分零点角频率，换电机时随 Kt、J 自动给出初值。
#define FOC_SPEED_IDEAL_GAIN_RPM_PER_S_PER_A \
  ((MOTOR_TORQUE_CONSTANT_NM_PER_A / MOTOR_ROTOR_INERTIA_KG_M2) * (60.0f / 6.28318530718f))
// 无参数的 foc speedtest 沿用用户当前档。零点跟随带宽变化，单改带宽时 Ki 不变。
// 2.65 Hz × 44.5 Hz 来源于历史积分增益。要独立调整 Ki，只改这个乘积。
#define FOC_SPEED_PROPORTIONAL_BANDWIDTH_HZ  130.0f  //单独控制 Kp
#define FOC_SPEED_INTEGRAL_PRODUCT_HZ2       (2.65f * 44.5f * 5.0f)  // 单独控制 Ki
#define FOC_SPEED_INTEGRAL_ZERO_HZ \
  (FOC_SPEED_INTEGRAL_PRODUCT_HZ2 / FOC_SPEED_PROPORTIONAL_BANDWIDTH_HZ)
#define FOC_SPEED_OMEGA_RAD_S (6.28318530718f * FOC_SPEED_PROPORTIONAL_BANDWIDTH_HZ)
#define FOC_SPEED_TEST_TARGET_RPM        10.0f   // 低速试验目标机械转速，rpm
#define FOC_SPEED_KP_A_PER_RPM (FOC_SPEED_OMEGA_RAD_S / FOC_SPEED_IDEAL_GAIN_RPM_PER_S_PER_A) // Kp比例系数，A/rpm
#define FOC_SPEED_KI_A_PER_RPM_S \
  (FOC_SPEED_KP_A_PER_RPM * (6.28318530718f * FOC_SPEED_INTEGRAL_ZERO_HZ)) // Ki积分系数，A/(rpm·s)
// 首轮 0.05 A 限幅在空载重复试验中既出现饱和仍无法起转，也出现低速振荡；
// iqstep 的 0.08 A 档已能跟踪，整段相电流峰值约 0.20～0.25 A，低于 0.60 A 软件过流。
// 第二轮只放宽到 ±0.08 A 提供起转转矩余量；第二、三轮实测 iqref 保持段为 -0.012～0.063 A，仍未触及该限幅。
#define FOC_SPEED_IQ_LIMIT_A             0.08f   // 外环输出限幅，A，允许负值主动制动
#define FOC_SPEED_TEST_RAMP_MS          300U     // 目标从 0 线性上升到目标的时间，ms
#define FOC_SPEED_TEST_HOLD_MS          700U     // 目标保持及统计窗口，ms
#define FOC_SPEED_TEST_ZERO_MS          100U     // 结束时给定回零后的等待时间，ms
#define FOC_SPEED_TEST_MAX_RPM           40.0f   // 速度试验附加超速门限，比常规 60 rpm 更严格
// 对照档固定第五轮增益，不随当前档调整。slow 只降目标以辨别与转角相关的波动。
#define FOC_SPEED_BASE_TARGET_RPM       10.0f
#define FOC_SPEED_BASE_BANDWIDTH_HZ     67.0f
#define FOC_SPEED_BASE_ZERO_HZ          (2.65f * 44.5f / FOC_SPEED_BASE_BANDWIDTH_HZ)
#define FOC_SPEED_SLOW_TARGET_RPM        8.0f
// 仅 foc speedtest boost 的保持段启用。原 PI 不滤波，额外的比例支路只跟随慢变化。
// 支路单独限幅后仍与 PI 共用 ±0.08 A 总限幅。
#define FOC_SPEED_BOOST_RATIO            0.30f
#define FOC_SPEED_BOOST_TAU_MS          16.0f
#define FOC_SPEED_BOOST_LIMIT_A          0.008f
#define FOC_SPEED_TEST_ACTIVE_MS (FOC_SPEED_TEST_RAMP_MS + FOC_SPEED_TEST_HOLD_MS)
// motiontest 每方向各执行一次斜坡、恒速、减速和零速闭环。之后才撤销 PI。
#define FOC_MOTION_ZERO_MS           700U
#define FOC_MOTION_LEG_MS (2U * FOC_SPEED_TEST_RAMP_MS + FOC_SPEED_TEST_HOLD_MS + FOC_MOTION_ZERO_MS)
#define FOC_MOTION_ACTIVE_MS       (2U * FOC_MOTION_LEG_MS)
#define FOC_MOTION_TRACE_STRIDE       4U   // 每四拍合并记录，控制和保护仍每拍运行
#define FOC_MOTION_SETTLE_MS        100U
#define FOC_MOTION_SETTLE_RPM         2.0f
#define FOC_MOTION_LIMIT_MS          50U   // 连续达到 Iq 上限则中止
#ifndef FOC_SPEED_TRACE_ENABLE
#define FOC_SPEED_TRACE_ENABLE           1 // 设为 0 可释放 1000 × 12 B 诊断区
#endif

typedef enum
{
  FOC_SPEED_CONFIGURED,
  FOC_SPEED_BASE,
  FOC_SPEED_SLOW,
  FOC_SPEED_BOOST,
  FOC_SPEED_I75,
  FOC_SPEED_I125,
  FOC_SPEED_P90,
  FOC_SPEED_P90_I75,
  FOC_SPEED_P90_I125,
  FOC_SPEED_PROFILE_COUNT
} Foc_Speed_Profile_t;

typedef struct
{
  const char *name;
  float target_rpm;
  float bandwidth_hz;
  float kp;
  float ki;
  float boost_kp;          // 保持段附加的低通比例增益，A/rpm，0 表示普通 PI
} Foc_Speed_Config_t;

const Foc_Speed_Config_t *Foc_Speed_Config(Foc_Speed_Profile_t profile);
bool Foc_Speed_MotionAllowed(Foc_Speed_Profile_t profile);

typedef struct
{
  float target_rpm;        // 当前斜坡给定，rpm
  float feedback_rpm;      // 相邻控制拍之间的整段位移 / 实测时间，rpm
  float error_rpm;         // target_rpm - feedback_rpm，rpm
  float iq_ref_a;          // 速度 PI 输出并交给电流内环的 Iq 给定，A
  float p_output_a;        // 直接比例项与低通比例项之和，A
  float i_output_a;        // 积分项，A
  float iq_before_a;       // 下发本拍给定前的最后一个内环样本，A
  uint32_t current_count;  // 与 iq_before_a 对应的内环序号
  uint32_t update_count;   // 已运行的速度 PI 周期数
  uint32_t limit_cycles;   // 输出达到 ±FOC_SPEED_IQ_LIMIT_A 的周期数
  uint8_t enabled;         // 1 表示速度 PI 正在运行
} Foc_Speed_Data_t;

// 每段按 1 ms 统计，位移按带方向的编码器增量累加，允许跨越机械零点。
typedef struct
{
  uint32_t samples;
  float sum_rpm;
  float sum_error_sq;
  float sum_ref_a;
  int32_t travel_counts;
  float tail_abs_sum_rpm; // 仅零速段末 FOC_MOTION_SETTLE_MS 拍
} Foc_Motion_Segment_t;

// 速度试验运行器填写的统计快照，报告层只读取，不修改 PI 内部状态。
typedef struct
{
  float target_rpm;
  float hold_mean_rpm;
  float hold_rms_error_rpm;
  float hold_min_rpm;
  float hold_max_rpm;
  float peak_rpm;
  float overshoot_rpm;
  float iq_ref_min_a;
  float iq_ref_max_a;
  float iq_ref_mean_a;
  float i_integral_end_a;
  float exit_rpm;
  float exit_raw_rpm;
  float exit_fast_rpm;
  float peak_phase_a;
  float fast_min_rpm;
  float fast_max_rpm;
  float fast_rms_error_rpm;
  float fast_peak_rpm;     // 全程所有短窗中绝对值最大的有符号速度
  uint32_t fast_peak_n;    // 对应的 1 ms 序号，包含回零段和触发保护的拍
  uint32_t sample_gaps;
  uint32_t min_dt_us;
  uint32_t max_dt_us;
  uint32_t crc_errors;
  uint32_t spi_errors;
  uint32_t fast_resets;
  uint32_t hold_samples;
  uint32_t rise_ms;
  uint32_t speed_limit_cycles;
  uint32_t saturated_cycles;
  uint32_t isr_cycles_max;
  uint32_t elapsed_ms;
  Foc_Motion_Segment_t segment[4]; // 正恒速、第一次零速、反恒速、第二次零速
} Foc_Speed_Test_Stats_t;

// 在任务上下文启动一轮速度 PI，会清除上次的比例、积分和限幅统计。
void Foc_Speed_Begin(const Foc_Speed_Config_t *config);

// 仅由电机任务在 1 ms 节拍调用。holding 在保持段为真，其余阶段清除附加比例状态。
float Foc_Speed_Update(float target_rpm, float feedback_rpm, float dt_s,
                       float iq_before_a, uint32_t current_count, bool holding);

// 停止速度 PI 并把发布输出清零；调用者仍需把电流内环给定清零。
void Foc_Speed_Disable(void);

// 取得最近一次速度 PI 状态快照，供遥测使用。
void Foc_Speed_GetData(Foc_Speed_Data_t *data);

#ifdef __cplusplus
}
#endif

#endif // FOC_SPEED_H
