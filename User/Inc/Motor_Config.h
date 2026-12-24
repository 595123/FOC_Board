#ifndef MOTOR_CONFIG_H
#define MOTOR_CONFIG_H

// 电机型号与本体参数唯一配置入口。换用其他电机时先核对这一组实测/铭牌值，
// 再重新检查由它们生成的电流环增益、速度环初值和所有保护限值。
// 控制带宽、试验目标、软限幅等可调参数分别放在 Foc_Current.h、Foc_Speed.h、
// Foc_Diagnostics.h、Enc_FocCommissioning.h 和 Foc_Vf.h。
#define MOTOR_POLE_PAIRS                 11U       // 极对数，同时用于电角度换算和标定位置数
#define MOTOR_PHASE_RESISTANCE_OHM       7.045f    // 相电阻，Ω；相间14.09 Ω按Y接折半
#define MOTOR_PHASE_INDUCTANCE_H         0.00449f  // 相电感，H；相间8.98 mH按Y接折半，用于电流环初值
#define MOTOR_TORQUE_CONSTANT_NM_PER_A   0.33f     // 转矩常数估算，N·m/A；当前按5215派生值作速度环初值
#define MOTOR_ROTOR_INERTIA_KG_M2        3.38e-5f  // 转子转动惯量，kg·m²；用于速度环增益初值估算

// 铭牌参数仅作为换型核对、试验范围和后续额定运行设计的依据，不直接放宽试验限值。
#define MOTOR_RATED_VOLTAGE_V            24.0f
#define MOTOR_RATED_CURRENT_A            1.24f
#define MOTOR_RATED_SPEED_RPM            140.0f

#endif // MOTOR_CONFIG_H
