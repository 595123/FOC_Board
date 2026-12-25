#ifndef FOC_SPEED_TEST_H
#define FOC_SPEED_TEST_H

#include "Foc_Speed.h"
#include "Foc_Test.h"

#ifdef __cplusplus
extern "C" {
#endif

// 电机任务独占试验。撤销电流环后，调用者负责公共制动、关驱动和报告。
Foc_Test_Result_t Foc_SpeedTest_Run(const Foc_Speed_Config_t *config,
                                    Foc_Speed_Test_Stats_t *stats);
Foc_Test_Result_t Foc_MotionTest_Run(Foc_Speed_Profile_t profile, Foc_Speed_Test_Stats_t *stats);

// 控制台只发请求，遥测任务在电机空闲时导出最近一轮。开始新动作会中断导出。
bool Foc_SpeedTest_RequestTrace(void);
void Foc_SpeedTest_ServiceTrace(void);

#ifdef __cplusplus
}
#endif
#endif
