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
// 第六轮曾按第五轮完整轨迹把Kp从约0.004515提高到约0.005189 A/rpm（比例带宽67.0→77.0 Hz，积分零点2.65×44.5/77 Hz，Ki保持）。
// 用户自行烧录后三轮RMS为1.85/1.78/2.97 rpm（均2.20，仅比第五轮2.29降3.9%），只有第一轮明显改善，第二、三轮分别回退25.4%和2.4%。
// 第六轮第二轮后300 ms std回升到约2.26 rpm，摘要峰值21.69 rpm、iqref最小-0.034 A；第三轮peak_phase 0.19 A、RMS2.97 rpm；均未触发硬件保护但越过预设预警。
// 1 ms峰值比100 Hz轨迹最高值高2.52/6.87/1.37 rpm，均3.59、最坏6.87，超过第五轮均2.48、最坏3.15的停线；不能继续加Kp或放宽保护。
// 因此源码回退到已实测最佳的第五轮参数：Kp≈0.00451529 A/rpm、Ki仍约0.049934 A/(rpm·s)、Kd=0；先做高采样同步诊断，不再盲升比例增益。
#define FOC_SPEED_PROPORTIONAL_BANDWIDTH_HZ  100.0f
#define FOC_SPEED_INTEGRAL_ZERO_HZ            (2.65f * 44.5f / 100.0f)
#define FOC_SPEED_OMEGA_RAD_S (6.28318530718f * FOC_SPEED_PROPORTIONAL_BANDWIDTH_HZ)
#define FOC_SPEED_TEST_TARGET_RPM        10.0f   // 低速试验目标机械转速，rpm
#define FOC_SPEED_KP_A_PER_RPM (FOC_SPEED_OMEGA_RAD_S / FOC_SPEED_IDEAL_GAIN_RPM_PER_S_PER_A) // 比例系数，A/rpm
#define FOC_SPEED_KI_A_PER_RPM_S \
  (FOC_SPEED_KP_A_PER_RPM * (6.28318530718f * FOC_SPEED_INTEGRAL_ZERO_HZ)) // 积分系数，A/(rpm·s)
// 首轮 0.05 A 限幅在空载重复试验中既出现饱和仍无法起转，也出现低速振荡；
// iqstep 的 0.08 A 档已能跟踪，整段相电流峰值约 0.20～0.25 A，低于 0.60 A 软件过流。
// 第二轮只放宽到 ±0.08 A 提供起转转矩余量；第二、三轮实测 iqref 保持段为 -0.012～0.063 A，仍未触及该限幅。
#define FOC_SPEED_IQ_LIMIT_A             0.08f   // 外环输出限幅，A，允许负值主动制动
#define FOC_SPEED_TEST_RAMP_MS          300U     // 目标从 0 线性上升到目标的时间，ms
#define FOC_SPEED_TEST_HOLD_MS          700U     // 目标保持及统计窗口，ms
#define FOC_SPEED_TEST_ZERO_MS          100U     // 结束时给定回零后的等待时间，ms
#define FOC_SPEED_TEST_MAX_RPM           40.0f   // 速度试验附加超速门限，比常规 60 rpm 更严格
#define FOC_SPEED_FAST_STALE_LIMIT        5U     // rpm_fast 连续未更新的最大任务周期数

typedef struct
{
  float target_rpm;        // 当前斜坡给定，rpm
  float feedback_rpm;      // 使用 Encoder_Data_t.rpm_fast，rpm
  float error_rpm;         // target_rpm - feedback_rpm，rpm
  float iq_ref_a;          // 速度 PI 输出并交给电流内环的 Iq 给定，A
  float p_output_a;        // 比例项，A
  float i_output_a;        // 积分项，A
  uint32_t update_count;   // 已运行的速度 PI 周期数
  uint32_t limit_cycles;   // 输出达到 ±FOC_SPEED_IQ_LIMIT_A 的周期数
  uint8_t enabled;         // 1 表示速度 PI 正在运行
} Foc_Speed_Data_t;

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
  float peak_phase_a;
  uint32_t hold_samples;
  uint32_t rise_ms;
  uint32_t speed_limit_cycles;
  uint32_t saturated_cycles;
  uint32_t isr_cycles_max;
  uint32_t elapsed_ms;
} Foc_Speed_Test_Stats_t;

// 在任务上下文启动一轮速度 PI，会清除上次的比例、积分和限幅统计。
void Foc_Speed_Begin(void);

// 设置当前目标并执行一次 PI，返回 Iq 给定，A。仅由电机任务在 1 ms 节拍调用。
float Foc_Speed_Update(float target_rpm, float feedback_rpm);

// 停止速度 PI 并把发布输出清零；调用者仍需把电流内环给定清零。
void Foc_Speed_Disable(void);

// 取得最近一次速度 PI 状态快照，供遥测使用。
void Foc_Speed_GetData(Foc_Speed_Data_t *data);

#ifdef __cplusplus
}
#endif

#endif // FOC_SPEED_H
