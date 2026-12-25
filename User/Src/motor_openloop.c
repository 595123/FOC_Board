// 电机任务总调度：保留历史文件名与公共入口，实际执行与控制细节已拆到独立模块。
// 普通 V/f 见 Foc_Vf.c；标定/低压验证见 Enc_FocCommissioning.c；旧电流诊断见 Foc_Diagnostics.c。
// PWM、共享启动/安全收尾、请求单槽分别见 Motor_Pwm.c、Motor_Runtime.c、Motor_Requests.c。
// 速度试验时序见 Foc_SpeedTest.c，结果输出见 Foc_Report.c。
#include "motor_openloop.h"
#include "DeBug_Uart.h"
#include "Motor_Protection.h"
#include "Current_Sense.h"
#include "Encoder_Task.h"
#include "Foc_SpeedTest.h"
#include "Foc_Report.h"
#include "Foc_Diagnostics.h"
#include "Enc_FocCommissioning.h"
#include "Foc_Vf.h"
#include "Motor_Runtime.h"
#include "Motor_Requests.h"
#include "FreeRTOS.h"
#include "task.h"

_Static_assert(MOTOR_POLE_PAIRS > 0U, "标定位置数必须为正，才能覆盖整圈机械稳定点");
volatile uint32_t g_ol_state     = 0U;
volatile uint32_t g_ol_faults    = 0U;
volatile uint32_t g_ol_reversals = 0U;
volatile int32_t  g_ol_freq_mhz  = 0;    /* 当前电频率，单位 mHz（负 = 反转） */

void Motor_OpenLoop_Task(void *argument)
{
  (void)argument;

  for (;;)
  {
    Motor_Command_t command = Motor_Request_TakeIdle();
    Motor_Request_t request = command.type;
    if ((request == MOTOR_REQUEST_NONE) || (request == MOTOR_REQUEST_STOP))
    {
      vTaskDelay(pdMS_TO_TICKS(10U));
      continue;
    }

    if (request == MOTOR_REQUEST_FOC_CAL)
    {
      Motor_Fault_t fault = Motor_Protection_BoardStatus();
      uint8_t cal_result;
      float travel_deg = 0.0f;
      float align_deg = 0.0f;
      float align_span_deg = 0.0f;
      float electrical_offset_deg = 0.0f;
      float offset_range_deg = 0.0f;
      int8_t direction = 0;
      Foc_Cal_Result_t result;
      // 重做标定后若中止或失败，不允许复用上一次的有效标记。
      Encoder_SetFocCalibration(0, 0.0f, 0.0f);

      if ((fault == MOTOR_OK) && (Current_Sense_IsAdcReady() == 0U))
      {
        fault = MOTOR_CURRENT_ADC;
      }
      if (fault != MOTOR_OK)
      {
        g_ol_state = 3U;
        Foc_Report_CalibrationBlocked(fault);
        continue;
      }

      Foc_Report_CalibrationStart();
      result = Enc_FocCommissioning_Calibrate(&travel_deg, &align_deg, &align_span_deg,
                                              &direction, &electrical_offset_deg,
                                              &offset_range_deg);
      cal_result = Current_Sense_CalibrationResult();

      // 取消或正常完成后统一按保护状态收尾；保护已退出时不得再写制动波形。
      fault = Motor_Runtime_FocTestFinish();

      if (fault != MOTOR_OK)
      {
        g_ol_faults++;
      }
      if ((result != FOC_CAL_RESULT_OK) || (fault != MOTOR_OK))
      {
        Encoder_SetFocCalibration(0, 0.0f, 0.0f);
      }
      Foc_Report_CalibrationResult(result, fault, g_ol_faults, cal_result,
                                   direction, travel_deg, align_deg, align_span_deg,
                                   electrical_offset_deg, offset_range_deg);
      continue;
    }

    if (request == MOTOR_REQUEST_FOC_VERIFY)
    {
      Motor_Fault_t fault = Motor_Protection_BoardStatus();
      Encoder_FocCalibration_t calibration;
      float positive_travel_deg = 0.0f;
      float negative_travel_deg = 0.0f;
      float positive_peak_a = 0.0f;
      float negative_peak_a = 0.0f;
      Foc_Verify_Result_t result;

      if ((fault == MOTOR_OK) && (Current_Sense_IsAdcReady() == 0U))
      {
        fault = MOTOR_CURRENT_ADC;
      }
      if (!Encoder_GetFocCalibration(&calibration))
      {
        fault = MOTOR_ZERO_FAULT;
      }
      if (fault != MOTOR_OK)
      {
        g_ol_state = 3U;
        Foc_Report_VerificationBlocked(fault);
        continue;
      }

      Foc_Report_VerificationStart(&calibration);
      result = Enc_FocCommissioning_Verify(&positive_travel_deg, &negative_travel_deg,
                                           &positive_peak_a, &negative_peak_a);

      // 低压验证与闭环试验共用同一安全收尾顺序。
      fault = Motor_Runtime_FocTestFinish();

      if (fault != MOTOR_OK)
      {
        g_ol_faults++;
      }
      Foc_Report_VerificationResult(result, fault, g_ol_faults, &calibration,
                                    positive_travel_deg, negative_travel_deg,
                                    positive_peak_a, negative_peak_a);
      continue;
    }

    if (request == MOTOR_REQUEST_FOC_CURRENT)
    {
      Motor_Fault_t fault;
      Encoder_FocCalibration_t calibration;
      Foc_Cur_Stats_t stats = {0};
      Foc_Test_Result_t result;

      fault = Motor_Runtime_FocTestPrepare(&calibration);
      if (fault != MOTOR_OK)
      {
        Foc_Report_CurrentBlocked(fault);
        continue;
      }

      Foc_Report_CurrentStart(&calibration);
      result = Foc_Diagnostics_RunCurrentTest(&stats);
      fault = Motor_Runtime_FocTestFinish();
      if (fault != MOTOR_OK)
      {
        g_ol_faults++;
      }
      Foc_Report_CurrentResult(result, fault, g_ol_faults, &calibration, &stats);
      continue;
    }

    if (request == MOTOR_REQUEST_FOC_IQ_STEPS)
    {
      Motor_Fault_t fault;
      Encoder_FocCalibration_t calibration;
      Foc_Iq_Test_Stats_t stats = {0};
      Foc_Test_Result_t result;
      uint8_t selected_step = command.iq_step;

      fault = Motor_Runtime_FocTestPrepare(&calibration);
      if (fault != MOTOR_OK)
      {
        Foc_Report_IqStepBlocked(fault);
        continue;
      }

      if ((selected_step < 1U) || (selected_step > FOC_IQ_STEP_COUNT))
      {
        g_ol_state = 3U;
        Dbg_Printf("FOC_IQ failed: invalid step\r\n");
        continue;
      }
      stats.step[selected_step - 1U].command_a =
          (selected_step == 1U) ? FOC_IQ_STEP_1_A :
          (selected_step == 2U) ? FOC_IQ_STEP_2_A : FOC_IQ_STEP_3_A;
      Foc_Report_IqStepStart(selected_step, &calibration, &stats);
      result = Foc_Diagnostics_RunIqStep(&stats, selected_step);
      fault = Motor_Runtime_FocTestFinish();
      if (fault != MOTOR_OK)
      {
        g_ol_faults++;
      }
      Foc_Report_IqStepResult(result, fault, g_ol_faults, selected_step,
                              &calibration, &stats);
      continue;
    }

    if ((request == MOTOR_REQUEST_FOC_SPEED) || (request == MOTOR_REQUEST_FOC_MOTION))
    {
      const bool motion = request == MOTOR_REQUEST_FOC_MOTION;
      Motor_Fault_t fault;
      Encoder_FocCalibration_t calibration;
      Foc_Speed_Test_Stats_t stats = {0};
      Foc_Test_Result_t result;

      fault = Motor_Runtime_FocTestPrepare(&calibration);
      if (fault != MOTOR_OK)
      {
        if (motion) { Dbg_Printf("FOC_MOV blocked %s; run enc foccal first\r\n", Motor_Protection_Name(fault)); }
        else { Foc_Report_SpeedBlocked(fault); }
        continue;
      }

      const Foc_Speed_Config_t *config = Foc_Speed_Config(command.speed_profile);
      if ((config == NULL) || (calibration.direction != ENC_RPM_SIGN) ||
          (motion && !Foc_Speed_MotionAllowed(command.speed_profile)))
      {
        g_ol_state = 3U;
        Dbg_Printf("%s blocked: check speed profile and encoder direction\r\n", motion ? "FOC_MOV" : "FOC_SPD");
        continue;
      }
      if (motion)
      {
        Foc_Report_MotionStart(config);
        result = Foc_MotionTest_Run(command.speed_profile, &stats);
      }
      else
      {
        Foc_Report_SpeedStart(config);
        result = Foc_SpeedTest_Run(config, &stats);
      }
      fault = Motor_Runtime_FocTestFinish();
      if (fault != MOTOR_OK)
      {
        g_ol_faults++;
      }
      if (motion) { Foc_Report_MotionResult(result, fault, g_ol_faults, &stats); }
      else { Foc_Report_SpeedResult(result, fault, g_ol_faults, &stats); }
      continue;
    }

    // 按键/软件普通启动在同一电机任务上下文执行，细节封装在 V/f 模块。
    Foc_Vf_HandleStartRequest();
  }
}
