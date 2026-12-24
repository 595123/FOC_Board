#ifndef FOC_CURRENT_H
#define FOC_CURRENT_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include "Motor_Config.h"

// 20 kHz 采样电流环。电压、电流均为峰值的幅值不变 Clarke/Park 约定。
// R、L 来自 Motor_Config.h；换电机后由物理参数重新计算初值，再上板验证带宽与稳定性。
// 按 Kp=L*ωc、Ki=R*ωc 配置，初始穿越频率约 600 Hz，留出数字延迟和调参余量。
#define FOC_CURRENT_TS                  0.00005f
#define FOC_CURRENT_BANDWIDTH_HZ        600.0f
#define FOC_CURRENT_OMEGA_RAD_S (6.28318530718f * FOC_CURRENT_BANDWIDTH_HZ)
#define FOC_CURRENT_KP (MOTOR_PHASE_INDUCTANCE_H * FOC_CURRENT_OMEGA_RAD_S)
#define FOC_CURRENT_KI (MOTOR_PHASE_RESISTANCE_OHM * FOC_CURRENT_OMEGA_RAD_S)
#define FOC_CURRENT_VOLTAGE_LIMIT_V     8.0f
#define FOC_CURRENT_NOMINAL_VBUS_V      24.25f
#define FOC_CURRENT_REF_LIMIT_A         0.30f
#define FOC_CURRENT_SOFT_LIMIT_A        0.60f

typedef struct
{
  float ia;                    // A 相实测电流，A，流入电机为正
  float ib;
  float ic;
  float ialpha;                // Clarke 输出
  float ibeta;
  float id;                    // Park 输出，转子 d 轴电流，A
  float iq;                    // Park 输出，交轴电流，A
  float id_ref;                // 任务下发的 d 轴电流给定，A
  float iq_ref;                // 任务下发的 q 轴电流给定，A
  float vd;                    // 电流环输出 d 轴电压，V
  float vq;                    // 电流环输出 q 轴电压，V
  float theta_e_rad;           // 本周期使用的编码器电角度，rad
  float peak_phase_a;          // 启动以来最大的相电流绝对值，A
  uint32_t sample_count;       // 启动以来完成的电流环周期数
  uint32_t saturated_cycles;   // 电压矢量限幅周期数
  uint32_t isr_cycles_last;    // 最近一次电流环 ISR 的 DWT 周期数
  uint32_t isr_cycles_max;     // 启动以来最大 ISR 周期数
  uint8_t enabled;             // 1 表示电流环正在接管 TIM1 比较值
  uint8_t voltage_saturated;   // 最近一周期电压矢量是否被限幅
} Foc_Current_Data_t;

// 必须在电机任务已经完成 motor_start 且三相 PWM 已打开、占空比为零时调用。
// 只允许任务上下文调用。给定值超出 FOC_CURRENT_REF_LIMIT_A 时拒绝启动。
uint8_t Foc_Current_Start(float id_ref_a, float iq_ref_a);

// 斜坡运行期间由任务按 1 ms 更新给定。拒绝非有限值或超过给定上限的值。
uint8_t Foc_Current_SetReference(float id_ref_a, float iq_ref_a);

// 撤销电流环对 TIM1 的接管并清除积分器。调用后由任务写安全占空比或停机。
void Foc_Current_Stop(void);
uint8_t Foc_Current_IsActive(void);
bool Foc_Current_GetData(Foc_Current_Data_t *data);

// 仅由 ADC1 注入组完成中断在电流换算完成后调用，内部不再调用 FreeRTOS API。
// PWM 未打开、保护已退出或电流环未使能时直接返回，不修改 TIM1。
void Foc_Current_IsrSample(const volatile float phase_current_a[3]);

#ifdef __cplusplus
}
#endif

#endif // FOC_CURRENT_H
