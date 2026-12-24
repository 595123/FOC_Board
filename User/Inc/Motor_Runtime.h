#ifndef MOTOR_RUNTIME_H
#define MOTOR_RUNTIME_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "Motor_Protection.h"
#include "Encoder_Task.h"

// 静止判据的上板调试初值。启动前和复检中使用同一个机械角度基准。
#define OL_STILL_MS           20U    // 覆盖编码器两个 10 ms 测速窗口
#define OL_STILL_MAX_DEG      0.20f  // 相对起始位置的最大机械角偏移，跨 0° 取短弧
#define OL_STILL_MAX_RPM      2.0f   // 双向检查未滤波的机械转速 rpm_raw
#define OL_ENCODER_MAX_AGE_MS 2U     // 最近一帧有效角度的最大允许年龄

typedef enum
{
  MOTOR_START_BLOCKED,   // 板级条件不满足，或复检期间触发了保护
  MOTOR_START_NOT_STILL, // 唤醒驱动前无法确认静止，保留之前的故障锁存
  MOTOR_START_READY,
  MOTOR_START_CANCELLED
} Motor_StartResult_t;

// 电机任务上下文调用：先确认静止，再唤醒 DRV、校零并确认三相采样有效。
Motor_StartResult_t Motor_Runtime_Start(void);

// 返回非 0 允许继续，返回 0 表示 nFAULT、保护退出或收到停止请求。
// 会消费停止请求和按键变化；不得在控制台等非任务上下文调用。
uint8_t Motor_Runtime_CheckAbort(void);

// 机械角最短有符号差，单位度，范围 [-180, 180]；用于跨零°位移累计。
float Motor_Runtime_AngleDeltaDeg(float current_deg, float previous_deg);

// 三类 FOC 闭环试验共用的启动前检查，失败时把 g_ol_state 置为故障待机。
Motor_Fault_t Motor_Runtime_FocTestPrepare(Encoder_FocCalibration_t *calibration);

// FOC 类试验共用的安全收尾：必要时三低侧短接约 100 ms，再关驱动并发布故障状态。
Motor_Fault_t Motor_Runtime_FocTestFinish(void);

#ifdef __cplusplus
}
#endif

#endif // MOTOR_RUNTIME_H
