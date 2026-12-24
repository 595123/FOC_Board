#ifndef FOC_DIAGNOSTICS_H
#define FOC_DIAGNOSTICS_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include "Foc_Test.h"

// 首次真正闭环的小电流测试：先加 +Id 检验 d 轴定子锁住与电流反馈符号，
// 再交叉过渡到 +Iq 检验转矩方向与闭环跟踪。目标是电流而非转速。
#define FOC_CUR_TEST_ID_A           0.15f   // +d 轴给定电流，A
#define FOC_CUR_TEST_IQ_A           0.05f   // +q 轴给定上限，先保守限制加速转矩
#define FOC_CUR_TEST_RAMP_MS         200U   // 0 -> 给定值的线性斜坡
#define FOC_CUR_TEST_ID_HOLD_MS      500U   // +Id 保持及统计窗口
#define FOC_CUR_TEST_IQ_HOLD_MS     1200U   // +Iq 保持及统计窗口
#define FOC_CUR_TEST_RAMP_DOWN_MS    200U   // 给定回到 0 的斜坡
#define FOC_CUR_TEST_ZERO_HOLD_MS    100U   // 零电流给定期再保持
#define FOC_CUR_TEST_SPEED_TARGET_RPM 15.0f // Q 阶段的试验速度目标，不是正式速度环
#define FOC_CUR_TEST_SPEED_KP_A_PER_RPM 0.002f // 保守比例给定：静止时目标电流约 0.03 A
#define FOC_CUR_TEST_REVERSE_RPM        5.0f  // 正 Iq 阶段检测到明显反向速度立即退出
#define FOC_CUR_TEST_MAX_RPM         60.0f  // 独立软件超速保护，正常限速后不应触发
#define FOC_CUR_TEST_MIN_TRAVEL_DEG    5.0f // 正 Iq 应产生明显机械位移
#define FOC_CUR_TEST_TRACK_TOL_A       0.04f // 稳态平均跟踪误差初判门限

// 短时分档 Iq 试验参数。每条命令只执行选定的一个档位，不使用速度外环，
// 直接施加固定正向 q 轴电流，便于区分静摩擦/齿槽转矩与电流环跟踪问题。
#define FOC_IQ_STEP_COUNT              3U
#define FOC_IQ_STEP_1_A                0.03f
#define FOC_IQ_STEP_2_A                0.05f
#define FOC_IQ_STEP_3_A                0.08f
#define FOC_IQ_STEP_ID_A               0.15f
#define FOC_IQ_STEP_ID_RAMP_MS         200U
#define FOC_IQ_STEP_ID_HOLD_MS         300U
#define FOC_IQ_STEP_RAMP_MS             20U
#define FOC_IQ_STEP_HOLD_MS             40U
#define FOC_IQ_STEP_DOWN_MS             20U
// 实机空载 0.08 A 档在施加转矩后约 38 ms 即超过 60 rpm。保持该档幅值和
// 60 rpm 保护不变，仅把第三档改成短脉冲：5 ms 上升、10 ms 保持、5 ms 卸载。
// 0.03 A、0.05 A 档仍使用上面的 20 ms、40 ms、20 ms 时序。
#define FOC_IQ_STEP_3_RAMP_MS            5U
#define FOC_IQ_STEP_3_HOLD_MS           10U
#define FOC_IQ_STEP_3_DOWN_MS            5U
#define FOC_IQ_STEP_GAP_MS              50U
#define FOC_IQ_STEP_ZERO_HOLD_MS       100U
#define FOC_IQ_STEP_MAX_RPM            60.0f
// 试验保持窗口的采样误差门限：绝对下限 0.010 A，同时至少留出给定值的 25%。
// 0.03/0.05/0.08 A 档对应 0.0100/0.0125/0.0200 A；不能用固定的 0.04 A
// 去判定 0.03 A 档，否则实测电流为零时 RMS 误差 0.030 A 也会被误判为达标。
#define FOC_IQ_STEP_TRACK_FLOOR_A      0.010f
#define FOC_IQ_STEP_TRACK_RATIO        0.25f
#define FOC_IQ_STEP_MIN_TRAVEL_DEG     1.0f

typedef struct
{
  float travel_deg;
  float id_mean_d;
  float iq_mean_d;
  float id_mean_q;
  float iq_mean_q;
  float iq_ref_mean_q;
  float id_error_max_q;
  float iq_error_max_q;
  float id_error_rms_q;
  float iq_error_rms_q;
  float speed_mean_q;
  float speed_max_q;
  float exit_rpm;
  float peak_phase_a;
  uint32_t id_samples;
  uint32_t iq_samples;
  uint32_t isr_cycles_max;
  uint32_t saturated_cycles;
  uint32_t elapsed_ms;
} Foc_Cur_Stats_t;

typedef struct
{
  float command_a;
  float id_mean_a;
  float iq_mean_a;
  float id_error_rms_a;
  float iq_error_rms_a;
  float speed_mean_rpm;
  float speed_max_rpm;
  float travel_deg;
  uint32_t samples;
  uint32_t saturated_cycles;
} Foc_Iq_Step_Stats_t;

typedef struct
{
  float id_mean_a;
  float iq_mean_a;
  float id_error_rms_a;
  float iq_error_rms_a;
  float peak_phase_a;
  uint32_t id_samples;
  uint32_t isr_cycles_max;
  uint32_t saturated_cycles;
  uint32_t elapsed_ms;
  float exit_rpm;
  Foc_Iq_Step_Stats_t step[FOC_IQ_STEP_COUNT];
} Foc_Iq_Test_Stats_t;

// 旧比例限速电流试验由电机任务调用；返回值不是正式速度环结果。
Foc_Test_Result_t Foc_Diagnostics_RunCurrentTest(Foc_Cur_Stats_t *stats);

// 固定 Iq 单档试验，selected_step 只接受 1、2、3，对应 0.03/0.05/0.08 A。
Foc_Test_Result_t Foc_Diagnostics_RunIqStep(Foc_Iq_Test_Stats_t *stats,
                                           uint8_t selected_step);

#ifdef __cplusplus
}
#endif

#endif // FOC_DIAGNOSTICS_H
