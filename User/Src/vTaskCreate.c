#include "vTaskCreate.h"
#include "LED_R_Task.h"
#include "LED_G_Task.h"
#include "motor_openloop.h"
#include "Key_Task.h"
#include "Encoder_Task.h"
#include "Sense_Task.h"
#include "Telemetry_Task.h"
#include "Console_Task.h"
#include "EncCal_Task.h"
#include "DeBug_Uart.h"
#include "main.h"

//每个应用任务都有独立句柄，便于调试和使用 FreeRTOS 任务接口
TaskHandle_t LED_R_TaskHandle = NULL;
TaskHandle_t LED_G_TaskHandle = NULL;
TaskHandle_t Motor_OpenLoop_TaskHandle = NULL;
TaskHandle_t Key_TaskHandle = NULL;
TaskHandle_t Encoder_TaskHandle = NULL;
TaskHandle_t Sense_TaskHandle = NULL;
TaskHandle_t Telemetry_TaskHandle = NULL;
TaskHandle_t Console_TaskHandle = NULL;
TaskHandle_t EncCal_TaskHandle = NULL;

//创建任务时登记，调度器启动后由遥测任务读取
AppTaskReg_t g_app_tasks[APP_TASK_MAX];
volatile uint32_t g_app_task_count = 0U;

void AppTask_Register(TaskHandle_t handle, const char *name)
{
  uint32_t index = g_app_task_count;

  if (index < APP_TASK_MAX)
  {
    g_app_tasks[index].handle = handle;
    g_app_tasks[index].name = name;
    g_app_task_count = index + 1U;
  }
}

void TaskCreate(void)
{
  //调试输出互斥量在各任务运行前完成初始化
  //xTaskCreate 的栈深度以 StackType_t 为单位，本工程每个单位为 4 字节
  Dbg_Init();

  //红色 LED
  if (xTaskCreate(LED_R_Task, "LED_R", 100U, NULL, 2U, &LED_R_TaskHandle) != pdPASS)
  {
    Error_Handler();
    return;
  }
  AppTask_Register(LED_R_TaskHandle, "LED_R");

  //绿色 LED
  if (xTaskCreate(LED_G_Task, "LED_G", 100U, NULL, 2U, &LED_G_TaskHandle) != pdPASS)
  {
    Error_Handler();
    return;
  }
  AppTask_Register(LED_G_TaskHandle, "LED_G");

  //电机开环测试，处理实体按键和软件启停请求
  if (xTaskCreate(Motor_OpenLoop_Task, "MOT", 450U, NULL, 4U, &Motor_OpenLoop_TaskHandle) != pdPASS)
  {
    Error_Handler();
    return;
  }
  AppTask_Register(Motor_OpenLoop_TaskHandle, "MOT");

  //PC13 按键扫描，每 20 ms 采样，连续两次一致后确认状态
  if (xTaskCreate(Key_Task, "KEY", 100U, NULL, 2U, &Key_TaskHandle) != pdPASS)
  {
    Error_Handler();
    return;
  }
  AppTask_Register(Key_TaskHandle, "KEY");

  //MT6835 编码器角度和转速采样
  if (xTaskCreate(Encoder_Task, "ENC", 256U, NULL, 4U, &Encoder_TaskHandle) != pdPASS)
  {
    Error_Handler();
    return;
  }
  AppTask_Register(Encoder_TaskHandle, "ENC");

  //母线电压与板温采样
  if (xTaskCreate(Sense_Task, "SEN", 256U, NULL, 2U, &Sense_TaskHandle) != pdPASS)
  {
    Error_Handler();
    return;
  }
  AppTask_Register(Sense_TaskHandle, "SEN");

  //周期串口遥测与任务栈水位输出
  if (xTaskCreate(Telemetry_Task, "TEL", 384U, NULL, 2U, &Telemetry_TaskHandle) != pdPASS)
  {
    Error_Handler();
    return;
  }
  AppTask_Register(Telemetry_TaskHandle, "TEL");

  //串口命令控制台，通过遥测开关命令控制周期输出
  if (xTaskCreate(Console_Task, "CMD", 256U, NULL, 2U, &Console_TaskHandle) != pdPASS)
  {
    Error_Handler();
    return;
  }
  AppTask_Register(Console_TaskHandle, "CMD");

#if (ENC_CAL_MODE)
  //校准模式启用时创建 MT6835 自校准任务
  if (xTaskCreate(EncCal_Task, "CAL", 256U, NULL, 2U, &EncCal_TaskHandle) != pdPASS)
  {
    Error_Handler();
    return;
  }
  AppTask_Register(EncCal_TaskHandle, "CAL");
#endif
}
