#ifndef ENC_FOC_COMMISSIONING_H
#define ENC_FOC_COMMISSIONING_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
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
#define FOC_CAL_MAX_ALIGN_SPAN_DEG 2.0f
#define FOC_CAL_MAX_STEP_ERROR_DEG  8.0f  // 相邻稳定点的机械角增量，正常应接近 360/11 度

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
  FOC_CAL_RESULT_PROTECTION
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

// 执行一次方向辨识和多位置电角度零点标定，输出量单位分别为度、度和有符号方向。
Foc_Cal_Result_t Enc_FocCommissioning_Calibrate(float *travel_deg, float *align_deg,
                                                float *align_span_deg, int8_t *direction,
                                                float *electrical_offset_deg,
                                                float *offset_range_deg);

// 依次执行 +Vq、短接制动 100 ms、-Vq，返回两段机械位移及相电流峰值。
Foc_Verify_Result_t Enc_FocCommissioning_Verify(float *positive_travel_deg,
                                                float *negative_travel_deg,
                                                float *positive_peak_a,
                                                float *negative_peak_a);

#ifdef __cplusplus
}
#endif

#endif // ENC_FOC_COMMISSIONING_H
