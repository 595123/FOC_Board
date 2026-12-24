#ifndef TELEMETRY_TASK_H
#define TELEMETRY_TASK_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

// 普通模式各通道分频。VOFA+ 独占串口，只发七列 CSV，不属于 tel on 的普通通道。
#define TEL_PERIOD_MS          100U
#define TEL_CURRENT_PERIOD_MS   10U
#define TEL_VOFA_PERIOD_MS       1U

// 编译期开关：0 表示不编译对应数据块的打印代码，1 表示编译并允许运行时开启
#define TEL_ENABLE_SENSE   1
#define TEL_ENABLE_ENCODER 1
#define TEL_ENABLE_CURRENT 1
#define TEL_ENABLE_FOC     1
#define TEL_ENABLE_SPEED   1
#define TEL_ENABLE_RTOS    1

// 编译期开关：1 = 上电后自动开启所有已编译的数据块；0 = 上电静默，等待控制台命令
#define TEL_AUTO_START     0

// 运行期开关掩码，可通过控制台命令动态修改
#define TEL_FLAG_SENSE     0x01U
#define TEL_FLAG_ENCODER   0x02U
#define TEL_FLAG_RTOS      0x04U
#define TEL_FLAG_CURRENT   0x08U
#define TEL_FLAG_FOC       0x10U
#define TEL_FLAG_SPEED     0x20U

// 当前固件实际编译进来的数据块集合
#define TEL_SUPPORT_MASK (((TEL_ENABLE_SENSE != 0) ? TEL_FLAG_SENSE : 0U) | \
                          ((TEL_ENABLE_ENCODER != 0) ? TEL_FLAG_ENCODER : 0U) | \
                          ((TEL_ENABLE_CURRENT != 0) ? TEL_FLAG_CURRENT : 0U) | \
                          ((TEL_ENABLE_FOC != 0) ? TEL_FLAG_FOC : 0U) | \
                          ((TEL_ENABLE_SPEED != 0) ? TEL_FLAG_SPEED : 0U) | \
                          ((TEL_ENABLE_RTOS != 0) ? TEL_FLAG_RTOS : 0U))

// 周期打印采样快照、编码器快照、相电流和 RTOS 资源信息，USART2 发送由 DeBug_Uart.c 完成
void Telemetry_Task(void *argument);

// 运行期遥测开关，由控制台任务调用。SetMask 只保留编译进来的数据块
uint8_t Telemetry_GetMask(void);
void Telemetry_SetMask(uint8_t mask);

// 最近一次波形会话的发送统计，回到普通模式后用 tel 查看。
typedef struct
{
  uint32_t sent;      // DMA 发送完成帧数
  uint32_t failed;    // 发送失败或超时
  uint32_t missed;    // 连续有效采样期间错过的调度周期
} Telemetry_VofaStats_t;

Telemetry_VofaStats_t Telemetry_GetVofaStats(void);

#ifdef __cplusplus
}
#endif

#endif // TELEMETRY_TASK_H
