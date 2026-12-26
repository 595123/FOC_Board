#ifndef ENC_FOC_COMMISSIONING_H
#define ENC_FOC_COMMISSIONING_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include "Motor_Config.h"

// 编码器方向与电角度零点投运参数，只影响投运流程，不是正常拖动参数。
#define FOC_CAL_DIRECTION_HZ       2.0f
#define FOC_CAL_DIRECTION_MS       3000U
#define FOC_CAL_VECTOR_V           3.0f
#define FOC_CAL_VECTOR_RAMP_MS     500U
#define FOC_CAL_ALIGN_HOLD_MS      700U
#define FOC_CAL_MEAN_MS            300U
#define FOC_CAL_MULTI_POSITIONS    MOTOR_POLE_PAIRS // 每个机械极距采一个稳定点，数量随极对数自动确定
#define FOC_CAL_STEP_ROTATE_MS     1000U  // 每次缓慢转过一个电周期，即一个机械极距
#define FOC_CAL_MIN_TRAVEL_DEG     20.0f
#define FOC_CAL_MAX_ALIGN_SPAN_DEG 0.20f // 机械角，沿用启动静止检查的量级
#define FOC_CAL_MAX_STEP_ERROR_DEG  8.0f  // 相邻稳定点的机械角增量，正常应接近 360/11 度
// 本机历史 11 点 range 约 4～6°。以下是异常拒绝门槛（电角度），不用于修正测量值。
#define FOC_CAL_MAX_RANGE_DEG       10.0f
#define FOC_CAL_MAX_USE_ERROR_DEG   10.0f

// 初步 q 轴方向验证使用电压模式，不是闭环 Iq 调节。任一相电流超过
// 限值或转速过高立即结束。确认方向后再实现真正的电流 PI 环。
#define FOC_VERIFY_Q_V              0.5f
#define FOC_VERIFY_Q_RAMP_MS        200U
#define FOC_VERIFY_Q_HOLD_MS       1500U
#define FOC_VERIFY_NEUTRAL_MS       100U
#define FOC_VERIFY_CURRENT_LIMIT_A  0.5f
#define FOC_VERIFY_MAX_RPM         30.0f
#define FOC_VERIFY_MIN_TRAVEL_DEG   0.20f

typedef enum
{
  FOC_CAL_RESULT_OK,
  FOC_CAL_RESULT_CANCELLED,
  FOC_CAL_RESULT_START_FAILED,
  FOC_CAL_RESULT_ENCODER_FAILED,
  FOC_CAL_RESULT_MOVING,
  FOC_CAL_RESULT_PROTECTION,
  FOC_CAL_RESULT_TIMING,
  FOC_CAL_RESULT_TRAVEL,
  FOC_CAL_RESULT_STEP,
  FOC_CAL_RESULT_SPREAD,
  FOC_CAL_RESULT_MISMATCH
} Foc_Cal_Result_t;

typedef enum
{
  FOC_VERIFY_RESULT_OK,
  FOC_VERIFY_RESULT_CANCELLED,
  FOC_VERIFY_RESULT_START_FAILED,
  FOC_VERIFY_RESULT_ENCODER_FAILED,
  FOC_VERIFY_RESULT_CURRENT_LIMIT,
  FOC_VERIFY_RESULT_OVERSPEED,
  FOC_VERIFY_RESULT_PROTECTION
} Foc_Verify_Result_t;

typedef struct
{
  float mechanical_deg, span_deg, offset_deg;
  float alpha_a, beta_a; // 对齐采样窗的平均电流，仅用于诊断
} Foc_Cal_Point_t;

typedef struct
{
  Foc_Cal_Point_t point[FOC_CAL_MULTI_POSITIONS + 1U]; // check 可额外复测首点
  uint32_t count;
  int8_t direction;
  float travel_deg, align_deg, max_span_deg, step_error_deg;
  float offset_deg, range_deg, use_error_deg;
  float repeat_delta_deg, matched_mean_deg;
  float vbus_start_v, vbus_end_v, board_start_c, board_end_c;
} Foc_Cal_Stats_t;

// 仅测量并返回结果。调用者确认制动和关驱动成功后才可发布校准有效标志。
Foc_Cal_Result_t Enc_FocCommissioning_Calibrate(Foc_Cal_Stats_t *stats, bool check_first);

// 依次执行 +Vq、短接制动 100 ms、-Vq，返回两段机械位移及相电流峰值。
Foc_Verify_Result_t Enc_FocCommissioning_Verify(float *positive_travel_deg,
                                                float *negative_travel_deg,
                                                float *positive_peak_a,
                                                float *negative_peak_a);

#ifdef __cplusplus
}
#endif

#endif // ENC_FOC_COMMISSIONING_H
