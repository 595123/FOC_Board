#include "Console_Task.h"
#include "DeBug_Uart.h"
#include "Telemetry_Task.h"
#include "Motor_Protection.h"
#include "motor_openloop.h"
#include "Foc_SpeedTest.h"
#include "FreeRTOS.h"
#include "task.h"

#define CONSOLE_POLL_MS 20U
#define CONSOLE_LINE_SIZE 64U
#define PI_OPTIONS "cfg|i75|i125|p90|p90i75|p90i125"
#define FOC_USAGE "ERR usage: foc curtest|iqstep 1|2|3|speedtest [base|slow|boost|PI]|motiontest [PI]|trace|stop  PI=" PI_OPTIONS "\r\n"

static char s_line[CONSOLE_LINE_SIZE];
static uint8_t s_line_length;
static uint8_t s_line_overflow;

static void handle_line(char *line);
static void handle_tel(char *cursor);
static void handle_encoder(char *cursor);
static void handle_foc(char *cursor);
static char *next_token(char **cursor);
static uint8_t text_equals(const char *left, const char *right);
static void print_tel_state(void);
static void print_help(void);

void Console_Task(void *argument)
{
  (void)argument;

  for (;;)
  {
    uint8_t ch;
    uint8_t read_result;

    // 一次尽可能取完已经接收到的字节，行结束后再执行命令。
    while ((read_result = Dbg_ReadChar(&ch)) != 0U)
    {
      if (read_result == 2U)
      {
        // 溢出或硬件接收错误可能已经丢掉了停止命令。先撤销待启动请求并通知电机任务。
        Motor_OpenLoop_RequestStop();
        s_line_overflow = 1U;
        s_line_length = 0U;
        Dbg_Printf("ERR RX data lost, stop requested; send a newline before retry\r\n");
        continue;
      }

      if ((ch == '\r') || (ch == '\n'))
      {
        if (s_line_overflow != 0U)
        {
          Dbg_Printf("ERR line discarded\r\n");
          s_line_overflow = 0U;
          s_line_length = 0U;
        }
        else if (s_line_length > 0U)
        {
          s_line[s_line_length] = '\0';
          handle_line(s_line);
          s_line_length = 0U;
        }
      }
      else if ((ch == '\b') || (ch == 0x7FU))
      {
        if ((s_line_overflow == 0U) && (s_line_length > 0U))
        {
          s_line_length--;
        }
      }
      else if ((ch >= 0x20U) && (ch <= 0x7EU))
      {
        if (s_line_overflow == 0U)
        {
          if (s_line_length < (CONSOLE_LINE_SIZE - 1U))
          {
            s_line[s_line_length] = (char)ch;
            s_line_length++;
          }
          else
          {
            s_line_overflow = 1U;
          }
        }
      }
    }

    vTaskDelay(pdMS_TO_TICKS(CONSOLE_POLL_MS));
  }
}

static void handle_line(char *line)
{
  char *cursor = line;
  char *command = next_token(&cursor);

  if (command == NULL)
  {
    return;
  }
  if ((text_equals(command, "help") != 0U) || (text_equals(command, "?") != 0U))
  {
    if (next_token(&cursor) != NULL)
    {
      Dbg_Printf("ERR unexpected argument\r\n");
      return;
    }
    print_help();
    return;
  }
  if (text_equals(command, "tel") != 0U)
  {
    handle_tel(cursor);
    return;
  }
  if (text_equals(command, "enc") != 0U)
  {
    handle_encoder(cursor);
    return;
  }
  if (text_equals(command, "foc") != 0U)
  {
    handle_foc(cursor);
    return;
  }
  Dbg_Printf("ERR unknown command, type help\r\n");
}

static void handle_foc(char *cursor)
{
  char *operation = next_token(&cursor);
  char *step_text;

  if (operation == NULL)
  {
    Dbg_Printf(FOC_USAGE);
    return;
  }
  if (text_equals(operation, "curtest") != 0U)
  {
    if (next_token(&cursor) != NULL)
    {
      Dbg_Printf(FOC_USAGE);
      return;
    }
    if (Motor_OpenLoop_RequestFocCurrentTest())
    {
      Dbg_Printf("FOC_CUR queued, motor must be unloaded and free to turn\r\n");
    }
    else
    {
      Dbg_Printf("ERR foc curtest requires idle motor and encoder calibration\r\n");
    }
  }
  else if (text_equals(operation, "iqstep") != 0U)
  {
    uint8_t step_index = 0U;

    step_text = next_token(&cursor);
    if ((step_text != NULL) && (next_token(&cursor) == NULL))
    {
      if (text_equals(step_text, "1") != 0U) { step_index = 1U; }
      if (text_equals(step_text, "2") != 0U) { step_index = 2U; }
      if (text_equals(step_text, "3") != 0U) { step_index = 3U; }
    }
    if (step_index == 0U)
    {
      Dbg_Printf("ERR usage: foc iqstep 1|2|3\r\n");
    }
    else if (Motor_OpenLoop_RequestFocIqStep(step_index))
    {
      Dbg_Printf("FOC_IQ queued, step=%u, motor unloaded\r\n", (unsigned)step_index);
    }
    else
    {
      Dbg_Printf("ERR foc iqstep requires idle motor and encoder calibration\r\n");
    }
  }
  else if (text_equals(operation, "speedtest") || text_equals(operation, "motiontest"))
  {
    bool motion = text_equals(operation, "motiontest") != 0U;
    Foc_Speed_Profile_t profile = FOC_SPEED_CONFIGURED;
    char *mode = next_token(&cursor);
    if (mode != NULL)
    {
      unsigned i;
      for (i = 0; i < FOC_SPEED_PROFILE_COUNT; ++i)
      {
        profile = (Foc_Speed_Profile_t)i;
        if (text_equals(mode, Foc_Speed_Config(profile)->name)) { break; }
      }
      if (i == FOC_SPEED_PROFILE_COUNT || next_token(&cursor) != NULL ||
          (motion && !Foc_Speed_MotionAllowed(profile)))
      {
        Dbg_Printf(FOC_USAGE);
        return;
      }
    }
    if (motion ? Motor_OpenLoop_RequestFocMotionTest(profile) : Motor_OpenLoop_RequestFocSpeedTest(profile))
    {
      const Foc_Speed_Config_t *config = Foc_Speed_Config(profile);
      Dbg_Printf("%s queued mode=%s target=%s%s rpm, motor unloaded\r\n",
                 motion ? "FOC_MOV" : "FOC_SPD", config->name, motion ? "+/-" : "",
                 Dbg_FmtX1(config->target_rpm));
    }
    else
    {
      Dbg_Printf("ERR foc %s requires idle motor and encoder calibration\r\n", operation);
    }
  }
  else if (text_equals(operation, "trace") != 0U)
  {
    if (next_token(&cursor) != NULL) { Dbg_Printf("ERR usage: foc trace\r\n"); }
    else if (!Foc_SpeedTest_RequestTrace())
    {
      Dbg_Printf("ERR trace unavailable, requires idle motor and recorded speed test\r\n");
    }
  }
  else if (text_equals(operation, "stop") != 0U)
  {
    if (next_token(&cursor) != NULL)
    {
      Dbg_Printf(FOC_USAGE);
      return;
    }
    Motor_OpenLoop_RequestStop();
    Dbg_Printf("FOC stop requested\r\n");
  }
  else
  {
    Dbg_Printf(FOC_USAGE);
  }
}

static void handle_encoder(char *cursor)
{
  char *operation = next_token(&cursor);
  char *option = next_token(&cursor);
  bool check = option != NULL;
  if (!operation || (check && (!text_equals(operation, "foccal") || !text_equals(option, "check") ||
                              next_token(&cursor) != NULL)))
  {
    Dbg_Printf("ERR usage: enc foccal [check]|focverify\r\n");
    return;
  }

  if (text_equals(operation, "foccal") != 0U)
  {
    if (check ? Motor_OpenLoop_RequestFocCalibrationCheck() : Motor_OpenLoop_RequestFocCalibration())
    {
      Dbg_Printf("ENC_FOC calibration queued%s, keep motor unloaded\r\n",
                 check ? " (one extra electrical turn)" : "");
    }
    else
    {
      Dbg_Printf("ERR motor busy, calibration requires idle motor\r\n");
    }
  }
  else if (text_equals(operation, "focverify") != 0U)
  {
    if (Motor_OpenLoop_RequestFocVerification())
    {
      Dbg_Printf("ENC_FOC_VERIFY queued, low-voltage q-axis voltage test\r\n");
    }
    else
    {
      Dbg_Printf("ERR focverify requires idle motor and enc foccal in this boot\r\n");
    }
  }
  else
  {
    Dbg_Printf("ERR usage: enc foccal [check]|focverify\r\n");
  }
}

static void handle_tel(char *cursor)
{
  char *channel = next_token(&cursor);
  char *state;
  uint8_t flag = 0U;
  uint8_t enable;
  uint8_t mask;

  if (channel == NULL)
  {
    print_tel_state();
    return;
  }
  if (text_equals(channel, "vofa") != 0U)
  {
#if (TEL_ENABLE_CURRENT != 0)
    state = next_token(&cursor);
    if ((state == NULL) || (next_token(&cursor) != NULL) ||
        (!text_equals(state, "on") && !text_equals(state, "off")))
    {
      Dbg_Printf("ERR usage: tel vofa on|off\r\n");
      return;
    }
    bool enter = text_equals(state, "on") != 0U;
    if (!Dbg_SetVofaMode(enter))
    {
      Dbg_Printf("ERR USART2 baud switch failed\r\n");
    }
    else if (!enter)
    {
      print_tel_state();
    }
#else
    Dbg_Printf("ERR current telemetry not compiled in\r\n");
#endif
    return;
  }
  // 波形期仅接受退出命令，不改变普通模式之前的开关组合。
  if (Dbg_VofaActive() && !text_equals(channel, "off")) { return; }
  if (text_equals(channel, "on") != 0U)
  {
    if (next_token(&cursor) != NULL)
    {
      Dbg_Printf("ERR usage: tel on|off\r\n");
      return;
    }
    Telemetry_SetMask(TEL_SUPPORT_MASK);
    print_tel_state();
    return;
  }
  if (text_equals(channel, "off") != 0U)
  {
    if (next_token(&cursor) != NULL)
    {
      Dbg_Printf("ERR usage: tel on|off\r\n");
      return;
    }
    Telemetry_SetMask(0U);
    // tel off 是总关闭，退出 VOFA+ 后不恢复普通周期输出。
    if (Dbg_VofaActive() && !Dbg_SetVofaMode(false)) { return; }
    print_tel_state();
    return;
  }

  state = next_token(&cursor);
  if (state == NULL)
  {
    Dbg_Printf("ERR usage: tel <sense|enc|cur|foc|spd|rtos|vofa> <on|off>\r\n");
    return;
  }

  if (text_equals(channel, "sense") != 0U)
  {
    flag = TEL_FLAG_SENSE;
  }
  else if (text_equals(channel, "enc") != 0U)
  {
    flag = TEL_FLAG_ENCODER;
  }
  else if (text_equals(channel, "cur") != 0U)
  {
    flag = TEL_FLAG_CURRENT;
  }
  else if (text_equals(channel, "rtos") != 0U)
  {
    flag = TEL_FLAG_RTOS;
  }
  else if (text_equals(channel, "foc") != 0U)
  {
    flag = TEL_FLAG_FOC;
  }
  else if (text_equals(channel, "spd") != 0U)
  {
    flag = TEL_FLAG_SPEED;
  }
  else
  {
    Dbg_Printf("ERR unknown telemetry channel\r\n");
    return;
  }

  if ((text_equals(state, "on") != 0U) || (text_equals(state, "1") != 0U))
  {
    enable = 1U;
  }
  else if ((text_equals(state, "off") != 0U) || (text_equals(state, "0") != 0U))
  {
    enable = 0U;
  }
  else
  {
    Dbg_Printf("ERR state must be on or off\r\n");
    return;
  }

  if (next_token(&cursor) != NULL)
  {
    Dbg_Printf("ERR unexpected argument\r\n");
    return;
  }

  if ((flag & TEL_SUPPORT_MASK) == 0U)
  {
    Dbg_Printf("ERR telemetry channel not compiled in\r\n");
    return;
  }

  mask = Telemetry_GetMask();
  if (enable != 0U)
  {
    mask = (uint8_t)(mask | flag);
  }
  else
  {
    mask = (uint8_t)(mask & (uint8_t)~flag);
  }
  Telemetry_SetMask(mask);
  print_tel_state();
}

static char *next_token(char **cursor)
{
  char *text = *cursor;
  char *token;

  while ((*text == ' ') || (*text == '\t'))
  {
    text++;
  }
  if (*text == '\0')
  {
    *cursor = text;
    return NULL;
  }

  token = text;
  while ((*text != '\0') && (*text != ' ') && (*text != '\t'))
  {
    text++;
  }
  if (*text != '\0')
  {
    *text = '\0';
    text++;
  }
  *cursor = text;
  return token;
}

static uint8_t text_equals(const char *left, const char *right)
{
  while ((*left != '\0') && (*right != '\0'))
  {
    char l = *left;
    char r = *right;

    if ((l >= 'A') && (l <= 'Z'))
    {
      l = (char)(l - 'A' + 'a');
    }
    if ((r >= 'A') && (r <= 'Z'))
    {
      r = (char)(r - 'A' + 'a');
    }
    if (l != r)
    {
      return 0U;
    }
    left++;
    right++;
  }
  return ((*left == '\0') && (*right == '\0')) ? 1U : 0U;
}

static void print_tel_state(void)
{
  uint8_t mask = Telemetry_GetMask();
  Telemetry_VofaStats_t stats = Telemetry_GetVofaStats();
  // 退出后电脑端可能还没切回 230400，可以再次发 tel 查看本次会话和保护状态。
  Dbg_Printf("TEL sense=%u enc=%u cur=%u foc=%u spd=%u rtos=%u vofa=0 sent=%lu failed=%lu missed=%lu board=%s trip=%s\r\n",
             (unsigned)((mask & TEL_FLAG_SENSE) != 0U),
             (unsigned)((mask & TEL_FLAG_ENCODER) != 0U),
             (unsigned)((mask & TEL_FLAG_CURRENT) != 0U),
             (unsigned)((mask & TEL_FLAG_FOC) != 0U),
             (unsigned)((mask & TEL_FLAG_SPEED) != 0U),
             (unsigned)((mask & TEL_FLAG_RTOS) != 0U),
             (unsigned long)stats.sent, (unsigned long)stats.failed, (unsigned long)stats.missed,
             Motor_Protection_Name(Motor_Protection_BoardStatus()),
             Motor_Protection_Name(Motor_Protection_Fault()));
}

static void print_help(void)
{
  Dbg_Printf("commands:\r\n");
  Dbg_Printf("  help                      show this help\r\n");
  Dbg_Printf("  tel                       show telemetry switches\r\n");
  Dbg_Printf("  tel on|off                normal channels on / all off\r\n");
  Dbg_Printf("  tel sense|enc|cur|foc|spd|rtos on|off  CUR/FOC/SPD 100Hz, others 10Hz\r\n");
  Dbg_Printf("  tel vofa on               switch to 921600, 1kHz CSV only\r\n");
  Dbg_Printf("  tel vofa off              send at 921600, return to 230400\r\n");
  Dbg_Printf("  enc foccal [check]        identify direction and electrical zero; check repeats first point\r\n");
  Dbg_Printf("  enc focverify             low-voltage +/- q-axis angle precheck\r\n");
  Dbg_Printf("  foc curtest               small-current closed-loop Id/Iq test\r\n");
  Dbg_Printf("  foc iqstep 1|2|3          single fixed Iq step test\r\n");
  Dbg_Printf("  foc speedtest [base|slow|boost|PI] one forward run\r\n");
  Dbg_Printf("  foc motiontest [PI]       forward, zero speed, reverse, zero speed\r\n");
  Dbg_Printf("  PI = " PI_OPTIONS "  percentages of cfg, default cfg\r\n");
  Dbg_Printf("  foc trace                 dump last speed or motion test after stop\r\n");
  Dbg_Printf("  foc stop                  request stop of the current test\r\n");
}
