#ifndef FOC_MOTION_H
#define FOC_MOTION_H

#include "Foc_Speed.h"
#include "Foc_Test.h"

// 每轮清零，仅电机任务在本次试验中读写。elapsed 从 0 开始，单位为 ms。
typedef struct
{
  uint32_t limited_ms;
  uint32_t opposite_ms;
} Foc_Motion_State_t;

float Foc_Motion_Target(uint32_t elapsed, float amplitude_rpm);
Foc_Test_Result_t Foc_Motion_Observe(Foc_Motion_State_t *state, Foc_Speed_Test_Stats_t *stats,
                                     uint32_t elapsed, int32_t directed_delta,
                                     const Foc_Speed_Data_t *sample);
// 在第一拍反向给定和最后一次撤销闭环之前检查，使用刚取得的反馈。
bool Foc_Motion_Settled(const Foc_Speed_Test_Stats_t *stats, uint32_t elapsed,
                        float rpm, float raw_rpm);

#endif
