#ifndef FOC_REPORT_H
#define FOC_REPORT_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "Motor_Protection.h"
#include "Encoder_Task.h"
#include "Enc_FocCommissioning.h"
#include "Foc_Diagnostics.h"
#include "Foc_Speed.h"

// 本模块只把任务结果整理成既有串口文本，不修改保护、给定或控制状态。
void Foc_Report_CalibrationBlocked(Motor_Fault_t fault);
void Foc_Report_CalibrationStart(void);
void Foc_Report_CalibrationResult(Foc_Cal_Result_t result, Motor_Fault_t fault,
                                  uint32_t fault_count, uint8_t cal_result,
                                  int8_t direction, float travel_deg, float align_deg,
                                  float align_span_deg, float electrical_offset_deg,
                                  float offset_range_deg);

void Foc_Report_VerificationBlocked(Motor_Fault_t fault);
void Foc_Report_VerificationStart(const Encoder_FocCalibration_t *calibration);
void Foc_Report_VerificationResult(Foc_Verify_Result_t result, Motor_Fault_t fault,
                                   uint32_t fault_count,
                                   const Encoder_FocCalibration_t *calibration,
                                   float positive_travel_deg, float negative_travel_deg,
                                   float positive_peak_a, float negative_peak_a);

void Foc_Report_CurrentBlocked(Motor_Fault_t fault);
void Foc_Report_CurrentStart(const Encoder_FocCalibration_t *calibration);
void Foc_Report_CurrentResult(Foc_Test_Result_t result, Motor_Fault_t fault,
                              uint32_t fault_count,
                              const Encoder_FocCalibration_t *calibration,
                              const Foc_Cur_Stats_t *stats);

void Foc_Report_IqStepBlocked(Motor_Fault_t fault);
void Foc_Report_IqStepStart(uint8_t selected_step,
                            const Encoder_FocCalibration_t *calibration,
                            const Foc_Iq_Test_Stats_t *stats);
void Foc_Report_IqStepResult(Foc_Test_Result_t result, Motor_Fault_t fault,
                             uint32_t fault_count, uint8_t selected_step,
                             const Encoder_FocCalibration_t *calibration,
                             const Foc_Iq_Test_Stats_t *stats);

void Foc_Report_SpeedBlocked(Motor_Fault_t fault);
void Foc_Report_SpeedStart(const Foc_Speed_Config_t *config);
void Foc_Report_SpeedResult(Foc_Test_Result_t result, Motor_Fault_t fault,
                            uint32_t fault_count, const Foc_Speed_Test_Stats_t *stats);
void Foc_Report_MotionStart(const Foc_Speed_Config_t *config);
void Foc_Report_MotionResult(Foc_Test_Result_t result, Motor_Fault_t fault,
                             uint32_t fault_count, const Foc_Speed_Test_Stats_t *stats);

#ifdef __cplusplus
}
#endif

#endif // FOC_REPORT_H
