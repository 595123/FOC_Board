#ifndef MOTOR_PROTECTION_H
#define MOTOR_PROTECTION_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// 板级硬限流，属于采样量程/功率级约束，不随电机型号放大。
// 每相瞬时绝对值。DRV8323H SOx 离电源轨 0.25 V 以内已超出保证线性区。
#define MOTOR_PHASE_LIMIT_A       4.0f
#define MOTOR_CSA_HEADROOM_V      0.25f
#define MOTOR_TEMP_LIMIT_C        50.0f
#define MOTOR_VBUS_MIN_V          23.0f
#define MOTOR_VBUS_MAX_V          28.0f
#define MOTOR_BOARD_PERIOD_MS     10U   // 20 kHz 下每 200 对 NTC / VBUS 检查一次
#define MOTOR_BOARD_TIMEOUT_MS    (2U * MOTOR_BOARD_PERIOD_MS + 5U)
#define MOTOR_BOARD_GOOD_BLOCKS   2U    // 连续两个健康窗口后允许显式启动

typedef enum
{
  MOTOR_OK = 0,
  MOTOR_UNDERVOLTAGE,
  MOTOR_OVERVOLTAGE,
  MOTOR_OVERTEMP,
  MOTOR_NTC_INVALID,
  MOTOR_BOARD_ADC,
  MOTOR_CURRENT_ADC,
  MOTOR_OVERCURRENT,
  MOTOR_CSA_RANGE,
  MOTOR_DRIVER_FAULT,
  MOTOR_ZERO_FAULT,
  MOTOR_ENCODER_FAULT,
  MOTOR_FOC_FAULT
} Motor_Fault_t;

// ADC2 每个完整窗口发布一次，ADC1 每个序列均检查独立的三相原始读数。
void Motor_Protection_BoardUpdate(Motor_Fault_t status);
Motor_Fault_t Motor_Protection_BoardStatus(void);
Motor_Fault_t Motor_Protection_CheckCurrent(uint16_t raw, float amps);
void Motor_Protection_Tick(void);

// Begin 只允许由上电校准或新启动请求调用，成功后唤醒 DRV。
// 故障立即撤销输出，锁存首个原因。End 正常关机也保留锁存。
bool Motor_Protection_Begin(void);
bool Motor_Protection_Active(void);
bool Motor_Protection_RequireCurrent(void);
void Motor_Protection_Trip(Motor_Fault_t reason);
void Motor_Protection_End(void);
Motor_Fault_t Motor_Protection_Fault(void);
const char *Motor_Protection_Name(Motor_Fault_t reason);

#ifdef __cplusplus
}
#endif
#endif
