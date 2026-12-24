#ifndef KEY_TASK_H
#define KEY_TASK_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

//PC13 实体按键扫描任务，消抖后在每次松开到按下的边沿累计一次
void Key_Task(void *argument);

// 读取从上电开始累计的实体按键次数。计数由按键任务更新
// 电机任务保存自己上次读到的次数，通过前后变化识别新按键
// 遥测读取该值用于显示，校准任务读取该值用于检测用户按键取消
uint32_t Key_GetPressCount(void);

#ifdef __cplusplus
}
#endif

#endif //KEY_TASK_H
