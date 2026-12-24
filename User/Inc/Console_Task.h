#ifndef CONSOLE_TASK_H
#define CONSOLE_TASK_H

#ifdef __cplusplus
extern "C" {
#endif

// USART2 命令控制台任务，轮询接收缓冲区并执行遥测开关命令
void Console_Task(void *argument);

#ifdef __cplusplus
}
#endif

#endif // CONSOLE_TASK_H
