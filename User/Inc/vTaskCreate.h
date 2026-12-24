#ifndef VTASKCREATE_H
#define VTASKCREATE_H

#ifdef __cplusplus
extern "C" {
#endif

#include "FreeRTOS.h"
#include "task.h"
#include <stdint.h>

//每个任务各自保存句柄，创建成功后由 xTaskCreate() 写入
//校准任务由 ENC_CAL_MODE 控制，关闭校准模式时其句柄为 NULL
extern TaskHandle_t LED_R_TaskHandle;
extern TaskHandle_t LED_G_TaskHandle;
extern TaskHandle_t Motor_OpenLoop_TaskHandle;
extern TaskHandle_t Key_TaskHandle;
extern TaskHandle_t Encoder_TaskHandle;
extern TaskHandle_t Sense_TaskHandle;
extern TaskHandle_t Telemetry_TaskHandle;
extern TaskHandle_t Console_TaskHandle;
extern TaskHandle_t EncCal_TaskHandle;

//遥测遍历注册表，使用任务句柄查询栈水位。容量为 8 个常规任务加 1 个校准任务
#define APP_TASK_MAX 9U

typedef struct
{
  TaskHandle_t handle;
  const char *name;
} AppTaskReg_t;

extern AppTaskReg_t g_app_tasks[APP_TASK_MAX];
extern volatile uint32_t g_app_task_count;

//在启动阶段登记已创建的任务，name 指向应用运行期间有效的字符串
void AppTask_Register(TaskHandle_t handle, const char *name);

//main() 完成外设初始化后调用一次，再启动 FreeRTOS 调度器
void TaskCreate(void);

#ifdef __cplusplus
}
#endif

#endif //VTASKCREATE_H
