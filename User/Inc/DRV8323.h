#ifndef DRV8323_H
#define DRV8323_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

// 上电初始化 DRV8323H 并完成 CSA 零点校准，必须在调度器启动前调用。
// 结束后 PWM 停止、DRV8323 处于睡眠，Current_Sense 中保存零点校准结果。
void DRV8323_Init(void);
// 调度器启动前的静态校零。运行期由电机任务在每次启动时独立复检。
uint8_t DRV8323_Calibrate(void);

void DRV8323_Enable(uint8_t enable);
void DRV8323_CalEnable(uint8_t enable);
// 芯片已唤醒且三路没有开关动作时，执行片内 CSA 失调修整。
void DRV8323_TrimCsa(void);

// 1 表示最近一次 ADC 零点校准通过。每次启动仍须复检。
uint8_t DRV8323_IsReady(void);

// nFAULT 引脚为低或软件已经锁存故障。
uint8_t DRV8323_FaultActive(void);
uint32_t DRV8323_GetFaultCount(void);

// DRV 唤醒并等待 tWAKE 后调用：确认 nFAULT 已释放并使能下降沿故障锁存。
// 返回 0 表示 nFAULT 仍为低电平，已锁存为故障；此时不要启动 PWM。
uint8_t DRV8323_ArmFaultMonitor(void);

// TIM1 三路 PWM 总开关：启动和停止都按整体执行，并保护 CCER/MOE 修改过程。
// 未布防、故障锁存或 nFAULT 有效时拒绝启动。停止输出后 TIM1 继续给 ADC2 提供时基。
uint8_t DRV8323_PwmStartAll(void);
void DRV8323_PwmStopAll(void);

#ifdef __cplusplus
}
#endif

#endif // DRV8323_H
