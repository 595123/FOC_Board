#include "Foc_Report.h"
#include "Current_Sense.h"
#include "DeBug_Uart.h"
#include "MT6835.h"
#include <math.h>

void Foc_Report_CalibrationBlocked(Motor_Fault_t fault)
{
  Dbg_Printf("ENC_FOC blocked %s\r\n", Motor_Protection_Name(fault));
}

void Foc_Report_CalibrationStart(void)
{
  Dbg_Printf("ENC_FOC start, f=%s Hz, vector=%s V, positions=%u\r\n",
             Dbg_FmtX1(FOC_CAL_DIRECTION_HZ), Dbg_FmtX1(FOC_CAL_VECTOR_V),
             (unsigned)FOC_CAL_MULTI_POSITIONS);
}

// 等公共制动、关闭驱动之后再打印各点，避免 UART 等待延长带电吸合时间。
static void report_points(const Foc_Cal_Stats_t *s)
{
  char a[DBG_VALUE_SIZE], b[DBG_VALUE_SIZE], c[DBG_VALUE_SIZE], d[DBG_VALUE_SIZE], e[DBG_VALUE_SIZE];
  for (uint32_t n = 0; n < s->count; ++n)
  {
    const Foc_Cal_Point_t *point = &s->point[n];
    Dbg_FormatFixed(a, sizeof(a), point->mechanical_deg, 4U);
    Dbg_FormatFixed(b, sizeof(b), point->span_deg, 4U);
    Dbg_FormatFixed(c, sizeof(c), point->offset_deg, 3U);
    Dbg_FormatFixed(d, sizeof(d), point->alpha_a * 1000.0f, 2U);
    Dbg_FormatFixed(e, sizeof(e), point->beta_a * 1000.0f, 2U);
    if (n < FOC_CAL_MULTI_POSITIONS)
    {
      Dbg_Printf("ENC_FOC sample %lu/%u align=%s deg span=%s deg offset=%s deg alpha_mA=%s beta_mA=%s\r\n",
                 (unsigned long)(n + 1U), (unsigned)FOC_CAL_MULTI_POSITIONS, a, b, c, d, e);
    }
    else
    {
      Dbg_Printf("ENC_FOC revisit align=%s deg span=%s deg offset=%s deg alpha_mA=%s beta_mA=%s\r\n",
                 a, b, c, d, e);
    }
  }
}

void Foc_Report_CalibrationResult(Foc_Cal_Result_t result, Motor_Fault_t fault,
                                  uint32_t fault_count, uint8_t cal_result,
                                  const Foc_Cal_Stats_t *s)
{
  report_points(s);
  if ((result == FOC_CAL_RESULT_OK) && (fault == MOTOR_OK))
  {
    Dbg_Printf("ENC_FOC env vbus_V=%s/%s board_C=%s/%s\r\n",
               Dbg_FmtX2(s->vbus_start_v), Dbg_FmtX2(s->vbus_end_v),
               Dbg_FmtX2(s->board_start_c), Dbg_FmtX2(s->board_end_c));
    if (s->count > FOC_CAL_MULTI_POSITIONS)
    {
      Dbg_Printf("ENC_FOC check revisit_minus_first=%s deg matched_mean=%s deg\r\n",
                 Dbg_FmtX2(s->repeat_delta_deg), Dbg_FmtX2(s->matched_mean_deg));
    }
    char align[DBG_VALUE_SIZE], span[DBG_VALUE_SIZE], measured[DBG_VALUE_SIZE];
    char used[DBG_VALUE_SIZE], range[DBG_VALUE_SIZE];
    Dbg_FormatFixed(align, sizeof(align), -s->use_error_deg * (float)s->direction / MOTOR_POLE_PAIRS, 4U);
    Dbg_Printf("ENC_FOC delta_meas_use=%s deg electrical, equivalent_mech=%s deg\r\n",
               Dbg_FmtX2(s->use_error_deg), align);
    Dbg_FormatFixed(align, sizeof(align), s->align_deg, 2U);
    Dbg_FormatFixed(span, sizeof(span), s->max_span_deg, 4U);
    Dbg_FormatFixed(measured, sizeof(measured), s->offset_deg, 2U);
    Dbg_FormatFixed(used, sizeof(used), ENCODER_FOC_INITIAL_OFFSET_DEG, 2U);
    Dbg_FormatFixed(range, sizeof(range), s->range_deg, 2U);
    Dbg_Printf("ENC_FOC OK dir=%d travel=%s deg align=%s deg span=%s deg offset_meas=%s deg offset_use=%s deg range=%s deg n=%u pole_pairs=%u\r\n",
               (int)s->direction, Dbg_FmtX1(s->travel_deg), align, span, measured, used, range,
               (unsigned)FOC_CAL_MULTI_POSITIONS, (unsigned)MOTOR_POLE_PAIRS);
  }
  else if (fault != MOTOR_OK)
  {
    Dbg_Printf("ENC_FOC stop by %s cal=%s (faults=%lu)\r\n",
               Motor_Protection_Name(fault), Current_Sense_CalResultStr(cal_result),
               (unsigned long)fault_count);
  }
  else
  {
    switch (result)
    {
      case FOC_CAL_RESULT_CANCELLED:
        Dbg_Printf("ENC_FOC cancelled by key or software request\r\n");
        break;
      case FOC_CAL_RESULT_MOVING:
        Dbg_Printf("ENC_FOC failed: rotor moving or alignment span too large\r\n");
        break;
      case FOC_CAL_RESULT_ENCODER_FAILED:
        Dbg_Printf("ENC_FOC failed: invalid, repeated or interrupted encoder data\r\n");
        break;
      case FOC_CAL_RESULT_TRAVEL:
        Dbg_Printf("ENC_FOC failed: direction travel=%s deg\r\n", Dbg_FmtX2(s->travel_deg));
        break;
      case FOC_CAL_RESULT_STEP:
        Dbg_Printf("ENC_FOC failed: pitch error=%s deg mechanical\r\n", Dbg_FmtX2(s->step_error_deg));
        break;
      case FOC_CAL_RESULT_SPREAD:
        Dbg_Printf("ENC_FOC failed: range=%s deg revisit_delta=%s deg\r\n",
                   Dbg_FmtX2(s->range_deg), Dbg_FmtX2(s->repeat_delta_deg));
        break;
      case FOC_CAL_RESULT_MISMATCH:
        Dbg_Printf("ENC_FOC failed: check direction and fixed offset dir=%d measured=%s fixed=%s\r\n",
                   (int)s->direction, Dbg_FmtX2(s->offset_deg), Dbg_FmtX2(ENCODER_FOC_INITIAL_OFFSET_DEG));
        break;
      case FOC_CAL_RESULT_TIMING:
        Dbg_Printf("ENC_FOC failed: missed calibration tick\r\n");
        break;
      case FOC_CAL_RESULT_PROTECTION:
        Dbg_Printf("ENC_FOC failed: protection or invalid current sample\r\n");
        break;
      default:
        Dbg_Printf("ENC_FOC failed: motor start unavailable\r\n");
        break;
    }
  }
}

void Foc_Report_VerificationBlocked(Motor_Fault_t fault)
{
  Dbg_Printf("ENC_FOC_VERIFY blocked %s; run enc foccal first\r\n",
             Motor_Protection_Name(fault));
}

void Foc_Report_VerificationStart(const Encoder_FocCalibration_t *calibration)
{
  Dbg_Printf("ENC_FOC_VERIFY start dir=%d offset=%s Vq=%s V current_guard=%s A\r\n",
             (int)calibration->direction,
             Dbg_FmtX1(calibration->electrical_offset_deg),
             Dbg_FmtX1(FOC_VERIFY_Q_V),
             Dbg_FmtX1(FOC_VERIFY_CURRENT_LIMIT_A));
}

void Foc_Report_VerificationResult(Foc_Verify_Result_t result, Motor_Fault_t fault,
                                   uint32_t fault_count,
                                   const Encoder_FocCalibration_t *calibration,
                                   float positive_travel_deg, float negative_travel_deg,
                                   float positive_peak_a, float negative_peak_a)
{
  if (fault != MOTOR_OK)
  {
    Dbg_Printf("ENC_FOC_VERIFY stop by %s (faults=%lu)\r\n",
               Motor_Protection_Name(fault), (unsigned long)fault_count);
  }
  else if (result == FOC_VERIFY_RESULT_OK)
  {
    uint8_t positive_ok = (positive_travel_deg * (float)calibration->direction >=
                           FOC_VERIFY_MIN_TRAVEL_DEG) ? 1U : 0U;
    uint8_t negative_ok = (negative_travel_deg * (float)calibration->direction <=
                           -FOC_VERIFY_MIN_TRAVEL_DEG) ? 1U : 0U;
    const char *verdict = ((positive_ok != 0U) && (negative_ok != 0U)) ? "PASS" :
                          ((fabsf(positive_travel_deg) < FOC_VERIFY_MIN_TRAVEL_DEG) &&
                           (fabsf(negative_travel_deg) < FOC_VERIFY_MIN_TRAVEL_DEG)) ?
                          "LOW_MOTION" : "CHECK_SIGN";

    Dbg_Printf("ENC_FOC_VERIFY %s qpos_d=%s deg qneg_d=%s deg ipos=%s A ineg=%s A\r\n",
               verdict, Dbg_FmtX2(positive_travel_deg), Dbg_FmtX2(negative_travel_deg),
               Dbg_FmtX2(positive_peak_a), Dbg_FmtX2(negative_peak_a));
  }
  else
  {
    switch (result)
    {
      case FOC_VERIFY_RESULT_CANCELLED:
        Dbg_Printf("ENC_FOC_VERIFY cancelled by key or software request\r\n");
        break;
      case FOC_VERIFY_RESULT_ENCODER_FAILED:
        Dbg_Printf("ENC_FOC_VERIFY failed: encoder sample invalid or stale\r\n");
        break;
      case FOC_VERIFY_RESULT_CURRENT_LIMIT:
      {
        char peak[DBG_VALUE_SIZE];
        float value = (positive_peak_a > negative_peak_a) ?
                      positive_peak_a : negative_peak_a;
        Dbg_FormatFixed(peak, sizeof(peak), value, 2U);
        Dbg_Printf("ENC_FOC_VERIFY stopped at %s A phase guard\r\n", peak);
        break;
      }
      case FOC_VERIFY_RESULT_OVERSPEED:
        Dbg_Printf("ENC_FOC_VERIFY stopped: speed exceeded %s rpm\r\n",
                   Dbg_FmtX1(FOC_VERIFY_MAX_RPM));
        break;
      case FOC_VERIFY_RESULT_PROTECTION:
        Dbg_Printf("ENC_FOC_VERIFY stopped by active protection or stale current\r\n");
        break;
      default:
        Dbg_Printf("ENC_FOC_VERIFY failed: motor start unavailable\r\n");
        break;
    }
  }
}

void Foc_Report_CurrentBlocked(Motor_Fault_t fault)
{
  Dbg_Printf("FOC_CUR blocked %s; run enc foccal first\r\n",
             Motor_Protection_Name(fault));
}

void Foc_Report_CurrentStart(const Encoder_FocCalibration_t *calibration)
{
  Dbg_Printf("FOC_CUR start dir=%d offset=%s Id=%s A, Iqmax=%s A, speed_target=%s rpm, hold=%u/%u ms\r\n",
             (int)calibration->direction,
             Dbg_FmtX1(calibration->electrical_offset_deg),
             Dbg_FmtX2(FOC_CUR_TEST_ID_A), Dbg_FmtX2(FOC_CUR_TEST_IQ_A),
             Dbg_FmtX1(FOC_CUR_TEST_SPEED_TARGET_RPM),
             (unsigned)FOC_CUR_TEST_ID_HOLD_MS, (unsigned)FOC_CUR_TEST_IQ_HOLD_MS);
}

void Foc_Report_CurrentResult(Foc_Test_Result_t result, Motor_Fault_t fault,
                              uint32_t fault_count,
                              const Encoder_FocCalibration_t *calibration,
                              const Foc_Cur_Stats_t *stats)
{
  if (fault != MOTOR_OK)
  {
    Dbg_Printf("FOC_CUR stop by %s (faults=%lu) phase_peak=%s A\r\n",
               Motor_Protection_Name(fault), (unsigned long)fault_count,
               Dbg_FmtX2(stats->peak_phase_a));
  }
  else if (result == FOC_TEST_RESULT_OK)
  {
    uint8_t d_ok = ((stats->id_samples > 0U) &&
                    (fabsf(stats->id_mean_d - FOC_CUR_TEST_ID_A) <= FOC_CUR_TEST_TRACK_TOL_A) &&
                    (fabsf(stats->iq_mean_d) <= FOC_CUR_TEST_TRACK_TOL_A)) ? 1U : 0U;
    uint8_t q_ok = ((stats->iq_samples > 0U) &&
                    (stats->id_error_rms_q <= FOC_CUR_TEST_TRACK_TOL_A) &&
                    (stats->iq_error_rms_q <= FOC_CUR_TEST_TRACK_TOL_A) &&
                    (stats->iq_ref_mean_q > 0.01f)) ? 1U : 0U;
    float directed_travel = stats->travel_deg * (float)calibration->direction;
    const char *verdict = ((d_ok != 0U) && (q_ok != 0U) &&
                           (directed_travel >= FOC_CUR_TEST_MIN_TRAVEL_DEG)) ? "PASS" :
                          ((d_ok == 0U) || (q_ok == 0U)) ? "CHECK_TRACK" :
                          (directed_travel <= -FOC_CUR_TEST_MIN_TRAVEL_DEG) ? "CHECK_SIGN" :
                          "LOW_MOTION";
    char id_d[DBG_VALUE_SIZE], iq_d[DBG_VALUE_SIZE];
    char id_q[DBG_VALUE_SIZE], iq_q[DBG_VALUE_SIZE];
    char iq_ref_q[DBG_VALUE_SIZE], rms_id[DBG_VALUE_SIZE], rms_iq[DBG_VALUE_SIZE];
    char err_id[DBG_VALUE_SIZE], err_iq[DBG_VALUE_SIZE];

    Dbg_FormatFixed(id_d, sizeof(id_d), stats->id_mean_d, 3U);
    Dbg_FormatFixed(iq_d, sizeof(iq_d), stats->iq_mean_d, 3U);
    Dbg_FormatFixed(id_q, sizeof(id_q), stats->id_mean_q, 3U);
    Dbg_FormatFixed(iq_q, sizeof(iq_q), stats->iq_mean_q, 3U);
    Dbg_FormatFixed(iq_ref_q, sizeof(iq_ref_q), stats->iq_ref_mean_q, 3U);
    Dbg_FormatFixed(rms_id, sizeof(rms_id), stats->id_error_rms_q, 3U);
    Dbg_FormatFixed(rms_iq, sizeof(rms_iq), stats->iq_error_rms_q, 3U);
    Dbg_FormatFixed(err_id, sizeof(err_id), stats->id_error_max_q, 3U);
    Dbg_FormatFixed(err_iq, sizeof(err_iq), stats->iq_error_max_q, 3U);
    Dbg_Printf("FOC_CUR D id=%s iq=%s A; Q id=%s iq=%s iqref=%s A\r\n",
               id_d, iq_d, id_q, iq_q, iq_ref_q);
    Dbg_Printf("FOC_CUR Q rms_err=id:%s iq:%s A max_err=id:%s iq:%s A\r\n",
               rms_id, rms_iq, err_id, err_iq);
    Dbg_Printf("FOC_CUR Q speed_mean=%s max=%s rpm, travel=%s deg, peak=%s A\r\n",
               Dbg_FmtX1(stats->speed_mean_q), Dbg_FmtX1(stats->speed_max_q),
               Dbg_FmtX2(stats->travel_deg), Dbg_FmtX2(stats->peak_phase_a));
    Dbg_Printf("FOC_CUR %s dir=%d n=%lu/%lu isr_max=%lu cyc sat=%lu\r\n",
               verdict, (int)calibration->direction,
               (unsigned long)stats->id_samples, (unsigned long)stats->iq_samples,
               (unsigned long)stats->isr_cycles_max, (unsigned long)stats->saturated_cycles);
  }
  else if (result == FOC_TEST_RESULT_OVERSPEED)
  {
    char id_d[DBG_VALUE_SIZE], iq_d[DBG_VALUE_SIZE];
    char id_q[DBG_VALUE_SIZE], iq_q[DBG_VALUE_SIZE], iq_ref_q[DBG_VALUE_SIZE];

    Dbg_FormatFixed(id_d, sizeof(id_d), stats->id_mean_d, 3U);
    Dbg_FormatFixed(iq_d, sizeof(iq_d), stats->iq_mean_d, 3U);
    Dbg_FormatFixed(id_q, sizeof(id_q), stats->id_mean_q, 3U);
    Dbg_FormatFixed(iq_q, sizeof(iq_q), stats->iq_mean_q, 3U);
    Dbg_FormatFixed(iq_ref_q, sizeof(iq_ref_q), stats->iq_ref_mean_q, 3U);
    Dbg_Printf("FOC_CUR stopped: speed exceeded %s rpm at %lu ms, rpm=%s travel=%s deg\r\n",
               Dbg_FmtX1(FOC_CUR_TEST_MAX_RPM), (unsigned long)stats->elapsed_ms,
               Dbg_FmtX1(stats->exit_rpm), Dbg_FmtX2(stats->travel_deg));
    Dbg_Printf("FOC_CUR partial D id=%s iq=%s A; Q id=%s iq=%s iqref=%s A peak=%s\r\n",
               id_d, iq_d, id_q, iq_q, iq_ref_q, Dbg_FmtX2(stats->peak_phase_a));
  }
  else if (result == FOC_TEST_RESULT_WRONG_DIRECTION)
  {
    Dbg_Printf("FOC_CUR stopped: unexpected reverse speed rpm=%s at %lu ms, travel=%s deg, peak=%s A\r\n",
               Dbg_FmtX1(stats->exit_rpm), (unsigned long)stats->elapsed_ms,
               Dbg_FmtX2(stats->travel_deg), Dbg_FmtX2(stats->peak_phase_a));
  }
  else if (result == FOC_TEST_RESULT_ENCODER_FAILED)
  {
    Dbg_Printf("FOC_CUR failed: encoder invalid or current loop stopped updating\r\n");
  }
  else if (result == FOC_TEST_RESULT_CANCELLED)
  {
    Dbg_Printf("FOC_CUR cancelled by key or software request, travel=%s deg\r\n",
               Dbg_FmtX2(stats->travel_deg));
  }
  else if (result == FOC_TEST_RESULT_PROTECTION)
  {
    Dbg_Printf("FOC_CUR stopped by active protection or stale current\r\n");
  }
  else
  {
    Dbg_Printf("FOC_CUR failed: motor start or FOC start unavailable\r\n");
  }
}

void Foc_Report_IqStepBlocked(Motor_Fault_t fault)
{
  Dbg_Printf("FOC_IQ blocked %s; run enc foccal first\r\n",
             Motor_Protection_Name(fault));
}

void Foc_Report_IqStepStart(uint8_t selected_step,
                            const Encoder_FocCalibration_t *calibration,
                            const Foc_Iq_Test_Stats_t *stats)
{
  uint32_t selected_hold_ms = (selected_step == FOC_IQ_STEP_COUNT) ?
                              FOC_IQ_STEP_3_HOLD_MS : FOC_IQ_STEP_HOLD_MS;

  Dbg_Printf("FOC_IQ start step=%u dir=%d offset=%s Id=%s A, Iq=%s A, hold=%u ms\r\n",
             (unsigned)selected_step,
             (int)calibration->direction,
             Dbg_FmtX1(calibration->electrical_offset_deg),
             Dbg_FmtX2(FOC_IQ_STEP_ID_A),
             Dbg_FmtX2(stats->step[selected_step - 1U].command_a),
             (unsigned)selected_hold_ms);
}

void Foc_Report_IqStepResult(Foc_Test_Result_t result, Motor_Fault_t fault,
                             uint32_t fault_count, uint8_t selected_step,
                             const Encoder_FocCalibration_t *calibration,
                             const Foc_Iq_Test_Stats_t *stats)
{
  if (fault != MOTOR_OK)
  {
    Dbg_Printf("FOC_IQ stop by %s (faults=%lu) phase_peak=%s A\r\n",
               Motor_Protection_Name(fault), (unsigned long)fault_count,
               Dbg_FmtX2(stats->peak_phase_a));
  }
  else if (result == FOC_TEST_RESULT_OK)
  {
    {
      uint32_t i = (uint32_t)(selected_step - 1U);
      const Foc_Iq_Step_Stats_t *step = &stats->step[i];
      float directed_travel = step->travel_deg * (float)calibration->direction;
      float track_tol = fabsf(step->command_a) * FOC_IQ_STEP_TRACK_RATIO;
      uint8_t d_track_ok;
      uint8_t q_track_ok;
      uint8_t track_ok;

      if (track_tol < FOC_IQ_STEP_TRACK_FLOOR_A)
      {
        track_tol = FOC_IQ_STEP_TRACK_FLOOR_A;
      }
      // 先检查 +Id 建立阶段的给定、均值与 RMS，再检查当前 Iq 档位。
      // 均值判据同时确认电流方向，避免把符号相反的小电流误判为跟踪正常。
      d_track_ok = ((stats->id_samples > 0U) &&
                    (fabsf(stats->id_mean_a - FOC_IQ_STEP_ID_A) <= track_tol) &&
                    (fabsf(stats->iq_mean_a) <= track_tol) &&
                    (stats->id_error_rms_a <= track_tol) &&
                    (stats->iq_error_rms_a <= track_tol)) ? 1U : 0U;
      q_track_ok = ((step->samples > 0U) &&
                    (fabsf(step->id_mean_a) <= track_tol) &&
                    (fabsf(step->iq_mean_a - step->command_a) <= track_tol) &&
                    (step->id_error_rms_a <= track_tol) &&
                    (step->iq_error_rms_a <= track_tol)) ? 1U : 0U;
      track_ok = ((d_track_ok != 0U) && (q_track_ok != 0U)) ? 1U : 0U;
      const char *verdict = (track_ok == 0U) ? "CHECK_TRACK" :
                            (directed_travel >= FOC_IQ_STEP_MIN_TRAVEL_DEG) ? "MOTION" :
                            (directed_travel <= -FOC_IQ_STEP_MIN_TRAVEL_DEG) ? "CHECK_SIGN" :
                            "LOW_MOTION";
      char cmd[DBG_VALUE_SIZE], id[DBG_VALUE_SIZE], iq[DBG_VALUE_SIZE];
      char rms_id[DBG_VALUE_SIZE], rms_iq[DBG_VALUE_SIZE];
      char speed[DBG_VALUE_SIZE], speed_max[DBG_VALUE_SIZE], travel[DBG_VALUE_SIZE];
      char tol[DBG_VALUE_SIZE];

      Dbg_FormatFixed(cmd, sizeof(cmd), step->command_a, 2U);
      Dbg_FormatFixed(id, sizeof(id), step->id_mean_a, 3U);
      Dbg_FormatFixed(iq, sizeof(iq), step->iq_mean_a, 3U);
      Dbg_FormatFixed(rms_id, sizeof(rms_id), step->id_error_rms_a, 3U);
      Dbg_FormatFixed(rms_iq, sizeof(rms_iq), step->iq_error_rms_a, 3U);
      Dbg_FormatFixed(speed, sizeof(speed), step->speed_mean_rpm, 1U);
      Dbg_FormatFixed(speed_max, sizeof(speed_max), step->speed_max_rpm, 1U);
      Dbg_FormatFixed(travel, sizeof(travel), step->travel_deg, 2U);
      // Dbg_FormatFixed 最多支持 3 位小数；4 位会返回 "fmt"。
      Dbg_FormatFixed(tol, sizeof(tol), track_tol, 3U);
      Dbg_Printf("FOC_IQ step=%lu cmd=%s A id=%s iq=%s rms_id/iq=%s/%s A speed_mean/max=%s/%s rpm travel=%s deg %s sat=%lu tol=%s A\r\n",
                 (unsigned long)selected_step, cmd, id, iq, rms_id, rms_iq,
                 speed, speed_max, travel, verdict,
                 (unsigned long)step->saturated_cycles, tol);
    }
    {
      char d_id[DBG_VALUE_SIZE], d_iq[DBG_VALUE_SIZE];
      char d_rms_id[DBG_VALUE_SIZE], d_rms_iq[DBG_VALUE_SIZE];

      Dbg_FormatFixed(d_id, sizeof(d_id), stats->id_mean_a, 2U);
      Dbg_FormatFixed(d_iq, sizeof(d_iq), stats->iq_mean_a, 2U);
      Dbg_FormatFixed(d_rms_id, sizeof(d_rms_id), stats->id_error_rms_a, 3U);
      Dbg_FormatFixed(d_rms_iq, sizeof(d_rms_iq), stats->iq_error_rms_a, 3U);
      Dbg_Printf("FOC_IQ done D_id=%s D_iq=%s D_rms_id/iq=%s/%s A peak=%s A isr_max=%lu cyc sat=%lu elapsed=%lu ms\r\n",
                 d_id, d_iq, d_rms_id, d_rms_iq,
                 Dbg_FmtX2(stats->peak_phase_a), (unsigned long)stats->isr_cycles_max,
                 (unsigned long)stats->saturated_cycles, (unsigned long)stats->elapsed_ms);
    }
  }
  else if (result == FOC_TEST_RESULT_OVERSPEED)
  {
    Dbg_Printf("FOC_IQ stopped: speed exceeded %s rpm at %lu ms, rpm=%s peak=%s A\r\n",
               Dbg_FmtX1(FOC_IQ_STEP_MAX_RPM), (unsigned long)stats->elapsed_ms,
               Dbg_FmtX1(stats->exit_rpm), Dbg_FmtX2(stats->peak_phase_a));
  }
  else if (result == FOC_TEST_RESULT_WRONG_DIRECTION)
  {
    Dbg_Printf("FOC_IQ stopped: unexpected reverse speed rpm=%s at %lu ms, peak=%s A\r\n",
               Dbg_FmtX1(stats->exit_rpm), (unsigned long)stats->elapsed_ms,
               Dbg_FmtX2(stats->peak_phase_a));
  }
  else if (result == FOC_TEST_RESULT_CANCELLED)
  {
    Dbg_Printf("FOC_IQ cancelled by key or software request\r\n");
  }
  else if (result == FOC_TEST_RESULT_ENCODER_FAILED)
  {
    Dbg_Printf("FOC_IQ failed: encoder invalid or current loop stopped updating\r\n");
  }
  else
  {
    Dbg_Printf("FOC_IQ failed: motor start or FOC start unavailable\r\n");
  }
}

void Foc_Report_SpeedBlocked(Motor_Fault_t fault)
{
  Dbg_Printf("FOC_SPD blocked %s; run enc foccal first\r\n",
             Motor_Protection_Name(fault));
}

void Foc_Report_MotionStart(const Foc_Speed_Config_t *config)
{
  char kp[DBG_VALUE_SIZE], ki[DBG_VALUE_SIZE], limit[DBG_VALUE_SIZE];
  Dbg_FormatFixed(kp, sizeof(kp), config->kp, 6U);
  Dbg_FormatFixed(ki, sizeof(ki), config->ki, 6U);
  Dbg_FormatFixed(limit, sizeof(limit), FOC_SPEED_IQ_LIMIT_A, 3U);
  Dbg_Printf("FOC_MOV start preset=%s target=+/-%s rpm Kp=%s Ki=%s Iqlim=+/-%s A guard=%s rpm\r\n",
             config->name, Dbg_FmtX1(config->target_rpm), kp, ki, limit, Dbg_FmtX1(FOC_SPEED_TEST_MAX_RPM));
  Dbg_Printf("FOC_MOV leg=up/hold/down/zero %u/%u/%u/%u ms x2 settle=%s rpm last=%u ms\r\n",
             (unsigned)FOC_SPEED_TEST_RAMP_MS, (unsigned)FOC_SPEED_TEST_HOLD_MS,
             (unsigned)FOC_SPEED_TEST_RAMP_MS, (unsigned)FOC_MOTION_ZERO_MS,
             Dbg_FmtX1(FOC_MOTION_SETTLE_RPM), (unsigned)FOC_MOTION_SETTLE_MS);
}

static const char *motion_reason(Foc_Test_Result_t result)
{
  switch (result)
  {
    case FOC_TEST_RESULT_CANCELLED: return "cancelled";
    case FOC_TEST_RESULT_ENCODER_FAILED: return "encoder";
    case FOC_TEST_RESULT_OVERSPEED: return "overspeed";
    case FOC_TEST_RESULT_WRONG_DIRECTION: return "wrong_direction";
    case FOC_TEST_RESULT_TIMING: return "timing";
    case FOC_TEST_RESULT_PROTECTION: return "protection_or_current";
    case FOC_TEST_RESULT_NOT_SETTLED: return "not_settled";
    case FOC_TEST_RESULT_LOW_MOTION: return "low_motion";
    case FOC_TEST_RESULT_IQ_LIMIT: return "iq_limit";
    default: return "start_or_PI";
  }
}

void Foc_Report_MotionResult(Foc_Test_Result_t result, Motor_Fault_t fault,
                             uint32_t fault_count, const Foc_Speed_Test_Stats_t *s)
{
  static const char *const names[] = {"fwd", "zero1", "rev", "zero2"};
  for (unsigned i = 0U; i < 4U; ++i)
  {
    const Foc_Motion_Segment_t *seg = &s->segment[i];
    if (seg->samples == 0U) { continue; }
    float n = (float)seg->samples;
    float deg = (float)seg->travel_counts * (360.0f / (float)MT6835_ANGLE_MAX);
    char mean[DBG_VALUE_SIZE], rms[DBG_VALUE_SIZE], travel[DBG_VALUE_SIZE], iq[DBG_VALUE_SIZE];
    Dbg_FormatFixed(mean, sizeof(mean), seg->sum_rpm / n, 3U);
    Dbg_FormatFixed(rms, sizeof(rms), sqrtf(seg->sum_error_sq / n), 3U);
    Dbg_FormatFixed(travel, sizeof(travel), deg, 3U);
    Dbg_FormatFixed(iq, sizeof(iq), seg->sum_ref_a * 1000.0f / n, 2U);
    Dbg_Printf("FOC_MOV %s n=%lu mean=%s rms_err=%s rpm travel_deg=%s iqref_mA=%s\r\n",
               names[i], (unsigned long)seg->samples, mean, rms, travel, iq);
    if ((i & 1U) && seg->samples == FOC_MOTION_ZERO_MS)
    {
      Dbg_Printf("FOC_MOV %s tail_abs_rpm=%s\r\n", names[i],
                 Dbg_FmtX2(seg->tail_abs_sum_rpm / (float)FOC_MOTION_SETTLE_MS));
    }
  }
  Dbg_Printf("FOC_MOV obs dt_us=%lu/%lu peak2k=%s peak_n=%lu gaps=%lu crc=%lu spi=%lu reset=%lu\r\n",
             (unsigned long)s->min_dt_us, (unsigned long)s->max_dt_us, Dbg_FmtX2(s->fast_peak_rpm),
             (unsigned long)s->fast_peak_n, (unsigned long)s->sample_gaps,
             (unsigned long)s->crc_errors, (unsigned long)s->spi_errors, (unsigned long)s->fast_resets);
  Dbg_Printf("FOC_MOV iq lim_cyc=%lu sat=%lu peak_phase=%s A isr_max=%lu\r\n",
             (unsigned long)s->speed_limit_cycles, (unsigned long)s->saturated_cycles,
             Dbg_FmtX2(s->peak_phase_a), (unsigned long)s->isr_cycles_max);
  if (fault != MOTOR_OK)
  {
    Dbg_Printf("FOC_MOV stopped reason=%s faults=%lu elapsed=%lu ms\r\n",
               Motor_Protection_Name(fault), (unsigned long)fault_count, (unsigned long)s->elapsed_ms);
  }
  else if (result == FOC_TEST_RESULT_OK)
  {
    Dbg_Printf("FOC_MOV done elapsed=%lu ms\r\n", (unsigned long)s->elapsed_ms);
  }
  else
  {
    Dbg_Printf("FOC_MOV stopped reason=%s elapsed=%lu ms rpm=%s fast=%s raw=%s\r\n",
               motion_reason(result), (unsigned long)s->elapsed_ms,
               Dbg_FmtX2(s->exit_rpm), Dbg_FmtX2(s->exit_fast_rpm), Dbg_FmtX2(s->exit_raw_rpm));
  }
}

void Foc_Report_SpeedStart(const Foc_Speed_Config_t *config)
{
  char target[DBG_VALUE_SIZE], kp[DBG_VALUE_SIZE], ki[DBG_VALUE_SIZE];
  char limit[DBG_VALUE_SIZE], guard[DBG_VALUE_SIZE];

  Dbg_FormatFixed(target, sizeof(target), config->target_rpm, 1U);
  Dbg_FormatFixed(kp, sizeof(kp), config->kp, 6U);
  Dbg_FormatFixed(ki, sizeof(ki), config->ki, 6U);
  Dbg_FormatFixed(limit, sizeof(limit), FOC_SPEED_IQ_LIMIT_A, 3U);
  Dbg_FormatFixed(guard, sizeof(guard), FOC_SPEED_TEST_MAX_RPM, 1U);
  Dbg_Printf("FOC_SPD start target=%s rpm Kp=%s Ki=%s A/(rpm.s) Iqlim=+/-%s A ramp/hold=%u/%u ms guard=%s rpm mode=%s fb=%sHz meas=delta1ms\r\n",
             target, kp, ki, limit,
             (unsigned)FOC_SPEED_TEST_RAMP_MS, (unsigned)FOC_SPEED_TEST_HOLD_MS,
             guard, config->name, Dbg_FmtX1(config->bandwidth_hz));
  if (config->boost_kp > 0.0f)
  {
    Dbg_FormatFixed(kp, sizeof(kp), config->boost_kp, 6U);
    Dbg_FormatFixed(limit, sizeof(limit), FOC_SPEED_BOOST_LIMIT_A, 3U);
    Dbg_Printf("FOC_SPD boost hold_only add_kp=%s tau_ms=%s cap_A=%s\r\n",
               kp, Dbg_FmtX1(FOC_SPEED_BOOST_TAU_MS), limit);
  }
}

void Foc_Report_SpeedResult(Foc_Test_Result_t result, Motor_Fault_t fault,
                            uint32_t fault_count, const Foc_Speed_Test_Stats_t *stats)
{
  Dbg_Printf("FOC_SPD obs dt_us=%lu/%lu fast_rms=%s fast_min=%s fast_max=%s peak2k=%s gaps=%lu crc=%lu spi=%lu reset=%lu peak_n=%lu\r\n",
             (unsigned long)stats->min_dt_us, (unsigned long)stats->max_dt_us,
             Dbg_FmtX2(stats->fast_rms_error_rpm), Dbg_FmtX2(stats->fast_min_rpm),
             Dbg_FmtX2(stats->fast_max_rpm), Dbg_FmtX2(stats->fast_peak_rpm),
             (unsigned long)stats->sample_gaps, (unsigned long)stats->crc_errors,
             (unsigned long)stats->spi_errors, (unsigned long)stats->fast_resets,
             (unsigned long)stats->fast_peak_n);
  if (fault != MOTOR_OK)
  {
    Dbg_Printf("FOC_SPD stop by %s (faults=%lu) phase_peak=%s A\r\n",
               Motor_Protection_Name(fault), (unsigned long)fault_count,
               Dbg_FmtX2(stats->peak_phase_a));
  }
  else if (result == FOC_TEST_RESULT_OK)
  {
    char mean_rpm[DBG_VALUE_SIZE], rms_rpm[DBG_VALUE_SIZE];
    char min_rpm[DBG_VALUE_SIZE], max_rpm[DBG_VALUE_SIZE];
    char peak_rpm[DBG_VALUE_SIZE], overshoot_rpm[DBG_VALUE_SIZE];
    char iq_mean[DBG_VALUE_SIZE], iq_min[DBG_VALUE_SIZE], iq_max[DBG_VALUE_SIZE];
    char i_end[DBG_VALUE_SIZE], phase_peak[DBG_VALUE_SIZE];
    uint32_t rise_reached = (stats->rise_ms != UINT32_MAX) ? 1U : 0U;
    uint32_t rise_ms = (rise_reached != 0U) ? stats->rise_ms : 0U;

    Dbg_FormatFixed(mean_rpm, sizeof(mean_rpm), stats->hold_mean_rpm, 2U);
    Dbg_FormatFixed(rms_rpm, sizeof(rms_rpm), stats->hold_rms_error_rpm, 2U);
    Dbg_FormatFixed(min_rpm, sizeof(min_rpm), stats->hold_min_rpm, 2U);
    Dbg_FormatFixed(max_rpm, sizeof(max_rpm), stats->hold_max_rpm, 2U);
    Dbg_FormatFixed(peak_rpm, sizeof(peak_rpm), stats->peak_rpm, 2U);
    Dbg_FormatFixed(overshoot_rpm, sizeof(overshoot_rpm), stats->overshoot_rpm, 2U);
    Dbg_FormatFixed(iq_mean, sizeof(iq_mean), stats->iq_ref_mean_a, 3U);
    Dbg_FormatFixed(iq_min, sizeof(iq_min), stats->iq_ref_min_a, 3U);
    Dbg_FormatFixed(iq_max, sizeof(iq_max), stats->iq_ref_max_a, 3U);
    Dbg_FormatFixed(i_end, sizeof(i_end), stats->i_integral_end_a, 3U);
    Dbg_FormatFixed(phase_peak, sizeof(phase_peak), stats->peak_phase_a, 2U);

    Dbg_Printf("FOC_SPD hold n=%lu rpm mean=%s rms_err=%s min=%s max=%s overshoot=%s peak=%s\r\n",
               (unsigned long)stats->hold_samples, mean_rpm, rms_rpm, min_rpm,
               max_rpm, overshoot_rpm, peak_rpm);
    Dbg_Printf("FOC_SPD iqref mean/min/max=%s/%s/%s A i_end=%s A lim_cyc=%lu sat=%lu isr_max=%lu\r\n",
               iq_mean, iq_min, iq_max, i_end,
               (unsigned long)stats->speed_limit_cycles,
               (unsigned long)stats->saturated_cycles,
               (unsigned long)stats->isr_cycles_max);
    Dbg_Printf("FOC_SPD done rise_reached=%u rise_ms=%lu elapsed=%lu ms peak_phase=%s A\r\n",
               (unsigned)rise_reached, (unsigned long)rise_ms,
               (unsigned long)stats->elapsed_ms, phase_peak);
  }
  else if (result == FOC_TEST_RESULT_OVERSPEED)
  {
    Dbg_Printf("FOC_SPD stopped: rpm=%s fast=%s raw=%s exceeded %s rpm at %lu ms peak=%s A\r\n",
               Dbg_FmtX2(stats->exit_rpm), Dbg_FmtX2(stats->exit_fast_rpm), Dbg_FmtX2(stats->exit_raw_rpm),
               Dbg_FmtX1(FOC_SPEED_TEST_MAX_RPM), (unsigned long)stats->elapsed_ms,
               Dbg_FmtX2(stats->peak_phase_a));
  }
  else if (result == FOC_TEST_RESULT_CANCELLED)
  {
    Dbg_Printf("FOC_SPD cancelled by key or software request at %lu ms\r\n",
               (unsigned long)stats->elapsed_ms);
  }
  else if (result == FOC_TEST_RESULT_TIMING)
  {
    Dbg_Printf("FOC_SPD failed: missed tick or invalid sample interval at %lu ms\r\n",
               (unsigned long)stats->elapsed_ms);
  }
  else if (result == FOC_TEST_RESULT_ENCODER_FAILED)
  {
    Dbg_Printf("FOC_SPD failed: encoder invalid, fast speed stale or reset at %lu ms\r\n",
               (unsigned long)stats->elapsed_ms);
  }
  else if (result == FOC_TEST_RESULT_PROTECTION)
  {
    Dbg_Printf("FOC_SPD stopped by active protection or stale current at %lu ms\r\n",
               (unsigned long)stats->elapsed_ms);
  }
  else
  {
    Dbg_Printf("FOC_SPD failed: motor start, FOC start or speed PI unavailable at %lu ms\r\n",
               (unsigned long)stats->elapsed_ms);
  }
}
