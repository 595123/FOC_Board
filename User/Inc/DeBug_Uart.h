#ifndef DEBUG_UART_H
#define DEBUG_UART_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>

// USART2 上电使用 CubeMX 配置的 230400 8N1，VOFA+ 模式临时切换到 921600。
// 发送使用 DMA 搬运，调用任务在互斥保护下等待传输完成。
// 每条消息最多发送 191 字节，浮点先转成字符串，再使用 %s 输出。
// 接收由 RXNE 中断写入环形缓冲，控制台任务通过 Dbg_ReadChar() 非阻塞读取。
void Dbg_Init(void);
void Dbg_Printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

// 只有控制台任务切换模式。波形模式下只接受专用 CSV 输出，避免普通日志污染波形。
bool Dbg_SetVofaMode(bool enable);
bool Dbg_VofaActive(void);
bool Dbg_VofaPrintf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

// Non-blocking read. Returns 1 for a byte, 2 for lost input, and 0 when empty.
// After return 2, discard the current line through its terminator. Console task only.
uint8_t Dbg_ReadChar(uint8_t *ch);

// USART2 中断入口调用，把接收字节写入环形缓冲并清除错误标志
void Dbg_UartIrqHandler(void);

#define DBG_VALUE_SIZE 16U

//调用者提供缓冲区，支持多任务。decimals 支持 0、1、2、3
//四舍五入并保留负号，特殊值输出 nan / inf / -inf，超出范围输出 ovf
//有限数的 decimals 超过 3 时输出 fmt
//size 大于 0 时保证以 '\0' 结尾，推荐使用 DBG_VALUE_SIZE 字节
void Dbg_FormatFixed(char *buffer, size_t size, float value, uint8_t decimals);

//兼容现有调用。每个接口有 4 个轮换的临时缓冲区，后续调用会覆盖旧结果
//跨任务传递或保存字符串时使用 Dbg_FormatFixed()
const char *Dbg_FmtX2(float value);
const char *Dbg_FmtX1(float value);

#ifdef __cplusplus
}
#endif

#endif // DEBUG_UART_H
