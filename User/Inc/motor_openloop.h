#ifndef MOTOR_OPENLOOP_H
#define MOTOR_OPENLOOP_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32g4xx_hal.h"
#include <stdbool.h>
#include "Motor_Config.h"
#include "Foc_Vf.h"
#include "Foc_Speed.h"
#include "Motor_Runtime.h"
#include "Motor_Pwm.h"
#include "Enc_FocCommissioning.h"
#include "Foc_Diagnostics.h"

// 文件名是历史接口，保留给控制台、编码器校准任务和调试器；当前职责是电机任务调度。
// 控制台和遥测只登记异步请求或读取状态，不在调用者上下文直接写 PWM。
// OL_VBUS_V 是当前台架母线的测量值，供电变化后要重测；不属于电机本体参数。
#define OL_VBUS_V 24.25f

// 调试器观察量：0=空闲；1/2=普通 V/f 对齐/运行；3=故障或启动拒绝；
// 4=编码器标定或低压验证；5=FOC 闭环试验。类型与名称供外部任务直接读取。
extern volatile uint32_t g_ol_state;
extern volatile uint32_t g_ol_faults;
extern volatile uint32_t g_ol_reversals;
extern volatile int32_t  g_ol_freq_mhz;

void Motor_OpenLoop_Task(void *argument);

// 异步请求入口由 Motor_Requests.c 实现。单槽合并，停止请求优先，不形成命令队列。
bool Motor_OpenLoop_RequestStart(void);
void Motor_OpenLoop_RequestStop(void);

// enc foccal：只要求空闲；成功后仍需用独立测得的固定偏置核对控制零点。
bool Motor_OpenLoop_RequestFocCalibration(void);
// enc foccal check：额外沿同方向转一个电周期，复测首个吸合点。
bool Motor_OpenLoop_RequestFocCalibrationCheck(void);
// enc focverify：使用本次上电标定，允许空载时执行低压 q 轴方向验证。
bool Motor_OpenLoop_RequestFocVerification(void);
// foc curtest：历史比例限速电流试验，不是正式速度环。
bool Motor_OpenLoop_RequestFocCurrentTest(void);
// foc iqstep 1|2|3：对应 0.03/0.05/0.08 A 固定 q 轴电流短脉冲。
bool Motor_OpenLoop_RequestFocIqStep(uint8_t step_index);
// foc speedtest：首轮有限时长低速速度 PI 试验。
bool Motor_OpenLoop_RequestFocSpeedTest(Foc_Speed_Profile_t profile);
// foc motiontest：正反转、斜坡减速和两次零速闭环。
bool Motor_OpenLoop_RequestFocMotionTest(Foc_Speed_Profile_t profile);

// 修改普通 V/f 目标电频率，Hz；编码器自校准时可把转速调到指定区间。
void Motor_OpenLoop_SetFreq(float hz);

#ifdef __cplusplus
}
#endif

#endif // MOTOR_OPENLOOP_H
