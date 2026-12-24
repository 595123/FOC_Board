// 普通三相正弦 V/f 拖动：频率规划、幅值给定及一次完整启动流程。
#include "Foc_Vf.h"
#include "motor_openloop.h"
#include "DeBug_Uart.h"
#include "DRV8323.h"
#include "Motor_Protection.h"
#include "Current_Sense.h"
#include "Motor_Pwm.h"
#include "Motor_Runtime.h"
#include "Motor_Requests.h"
#include "Motor_Math.h"
#include "math.h"
#include "FreeRTOS.h"
#include "task.h"

static int8_t s_dir = 1;                    // 上一次的频率符号，用来数换向次数
static volatile float s_freq_hz = OL_FREQ_HZ; // 当前目标电频率，Hz，可由 Motor_OpenLoop_SetFreq 修改

void Motor_OpenLoop_SetFreq(float hz)
{
  if ((hz >= 0.5f) && (hz <= 30.0f))
  {
    s_freq_hz = hz;
  }
}

/* 频率规划：返回带符号的电频率（正 = 正转，负 = 反转）
 * u = 对齐结束之后经过的时间（秒）
 *
 *   u < OL_RAMP_S : 0 -> +F 起步加速
 *   之后按 OL_REV_TEST 循环：
 *     保持 +F      (OL_REV_HOLD_S)
 *     +F -> -F     (OL_REV_TIME_S)   <- 急换向
 *     保持 -F      (OL_REV_HOLD_S)
 *     -F -> +F     (OL_REV_TIME_S)   <- 再换回来
 */
static float freq_profile(float u)
{
  const float F = s_freq_hz;    /* 当前目标频率，可被外部修改 */

#if (OL_REV_TEST)
  const float P = 2.0f * (OL_REV_HOLD_S + OL_REV_TIME_S);
  float f;
#endif

  if (u < OL_RAMP_S)
  {
    return OL_DIR * F * (u / OL_RAMP_S);
  }

#if (OL_REV_TEST)
  {
    float c = fmodf(u - OL_RAMP_S, P);

    if (c < OL_REV_HOLD_S)                       /* 正向保持 */
    {
      f = F;
    }
    else if (c < (OL_REV_HOLD_S + OL_REV_TIME_S))/* +F -> -F */
    {
      f = F * (1.0f - 2.0f * ((c - OL_REV_HOLD_S) / OL_REV_TIME_S));
    }
    else if (c < ((2.0f * OL_REV_HOLD_S) + OL_REV_TIME_S))  /* 反向保持 */
    {
      f = -F;
    }
    else                                          /* -F -> +F */
    {
      f = F * (-1.0f + 2.0f * ((c - (2.0f * OL_REV_HOLD_S) - OL_REV_TIME_S) / OL_REV_TIME_S));
    }
    return OL_DIR * f;
  }
#else
  return OL_DIR * F;
#endif
}

/* 对齐 + V/f 拖动，返回 1 表示按键或软件请求停止，0 表示保护停机。 */
static uint8_t run_sequence(void)
{
  const float align_s = (float)OL_ALIGN_MS * 0.001f;
  const float v_max   = OL_VBUS_V * MOTOR_PWM_K_MAX;     /* 调制比上限对应的相电压幅值 */
  TickType_t  next    = xTaskGetTickCount();
  uint32_t    n       = 0U;                    /* 已运行 ms */
  float       theta   = 0.0f;                  /* 电角度 rad */

  s_dir = (OL_DIR >= 0.0f) ? (int8_t)1 : (int8_t)-1;   /* 换向计数基准 */

  for (;;)
  {
    float t, f_e = 0.0f, ramp = 1.0f, v_amp, k;

    // 故障先于按键，异常停机禁止进入短接制动。
    if (DRV8323_FaultActive() != 0U) { Motor_Protection_Trip(MOTOR_DRIVER_FAULT); }
    if (!Motor_Protection_Active()) { return 0U; }

    /* 实体按键或软件停止请求。 */
    if (Motor_Request_Take(1U) == MOTOR_REQUEST_STOP)
    {
      return 1U;
    }

    t = (float)n * 0.001f;

    if (t < align_s)
    {
      /* 对齐：θ 固定为 0，200 ms 内把幅值拉满，避免电流冲击 */
      g_ol_state = 1U;
      ramp = t / 0.2f;
      if (ramp > 1.0f) { ramp = 1.0f; }
    }
    else
    {
      int8_t dir;

      f_e = freq_profile(t - align_s);

      /* 频率过零一次 = 一次换向 */
      dir = (f_e >= 0.0f) ? (int8_t)1 : (int8_t)-1;
      if (dir != s_dir)
      {
        s_dir = dir;
        g_ol_reversals++;
      }
      g_ol_freq_mhz = (int32_t)(f_e * 1000.0f);

      theta += TWO_PI_F * f_e * 0.001f;        /* 带符号：负频率 = 反转 */
      if (theta >= TWO_PI_F) { theta -= TWO_PI_F; }
      if (theta < 0.0f)      { theta += TWO_PI_F; }

      g_ol_state = 2U;
    }

    /* V/f：相电压幅值随 |频率| 线性上升，电流大致恒定 I ≈ (V_amp - E) / R
     *   0 Hz 时只有 IM 压降 -> V_OFFSET
     *   频率升高后反电动势上升 -> V_PER_HZ 补偿 */
    v_amp = OL_V_OFFSET_V + OL_V_PER_HZ * fabsf(f_e);
    if (v_amp > v_max) { v_amp = v_max; }
    if (v_amp < 0.0f)  { v_amp = 0.0f; }

    k = (v_amp / OL_VBUS_V) * ramp;

    /* 三相调制：SPWM 或 SVPWM（见 Motor_Pwm_Output3Phase）
     * 对齐阶段 theta 恒为 0（cos0=1, cos±120=-0.5） */
    Motor_Pwm_Output3Phase(k, theta);

    n++;
    (void)xTaskDelayUntil(&next, pdMS_TO_TICKS(1U));
  }
}

// 原普通按键/软件启动分支：板级检查、公共启动、V/f 拖动与停车收尾。
// 返回前已完成保护 End；故障计数只在保护确实给出非 OK 故障时递增。
void Foc_Vf_HandleStartRequest(void)
{
  uint8_t ok;
  Motor_Fault_t fault = Motor_Protection_BoardStatus();
  if ((fault == MOTOR_OK) && (Current_Sense_IsAdcReady() == 0U))
  {
    fault = MOTOR_CURRENT_ADC;
  }
  if (fault != MOTOR_OK)
  {
    g_ol_state = 3U;
    Dbg_Printf("MOT: start blocked %s\r\n", Motor_Protection_Name(fault));
    return;
  }

  // 上电因母线异常跳过校零时，本次静止复检同时建立首个合格参考。
  // 不重复调用会使驱动休眠的上电流程，避免下一次唤醒又改变校零条件。
  Dbg_Printf("MOT: start check f=%s Hz\r\n", Dbg_FmtX1(s_freq_hz));
  Motor_StartResult_t started = Motor_Runtime_Start();
  if (started == MOTOR_START_CANCELLED)
  {
    g_ol_state = 0U;
    Dbg_Printf("MOT: start cancelled\r\n");
    return;
  }
  uint8_t cal = Current_Sense_CalibrationResult();
  if (started == MOTOR_START_NOT_STILL)
  {
    g_ol_state = 3U;
    (void)Motor_Request_Take(1U);
    Dbg_Printf("MOT: start blocked ZERO cal=%s\r\n", Current_Sense_CalResultStr(cal));
    return;
  }
  ok = (started == MOTOR_START_READY) ? run_sequence() : 0U;

  // 正常停机制动期间继续监测，发生故障由中断直接关断。
  if ((ok != 0U) && Motor_Protection_Active())
  {
    Motor_Pwm_WriteCompare(0U, 0U, 0U);
    vTaskDelay(pdMS_TO_TICKS(100U));
    if (DRV8323_FaultActive() != 0U) { Motor_Protection_Trip(MOTOR_DRIVER_FAULT); }
  }
  Motor_Protection_End();
  fault = Motor_Protection_Fault();
  if ((ok == 0U) && (fault == MOTOR_OK))
  {
    // 发送启动日志期间可能刚好失去板级启动条件。
    fault = Motor_Protection_BoardStatus();
    if (fault == MOTOR_OK) { fault = MOTOR_BOARD_ADC; }
  }
  g_ol_freq_mhz = 0;
  g_ol_state = (fault == MOTOR_OK) ? 0U : 3U;
  if (fault != MOTOR_OK)
  {
    g_ol_faults++;
    // 丢弃故障发生前及制动期间积压的启动请求，不自动重启。
    (void)Motor_Request_Take(1U);
    Dbg_Printf("MOT: stop by %s (faults=%lu) cal=%s\r\n",
               Motor_Protection_Name(fault), (unsigned long)g_ol_faults, Current_Sense_CalResultStr(cal));
  }
  else
  {
    Dbg_Printf("MOT: stop (key or software request)\r\n");
  }
}
