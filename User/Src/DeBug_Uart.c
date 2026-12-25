// 调试串口负责格式化和阻塞发送，周期输出内容由 Telemetry_Task.c 组织。
#include "DeBug_Uart.h"
#include "usart.h"
#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define DBG_MESSAGE_SIZE 192U
#define DBG_TX_TIMEOUT_MS 100U
#define DBG_VOFA_BAUD 921600U
#define DBG_VOFA_TIMEOUT_MS 3U
#define DBG_LEGACY_BUFFERS 4U
#define DBG_RX_BUFFER_SIZE 256U
#define DBG_RX_BUFFER_MASK (DBG_RX_BUFFER_SIZE - 1U)

enum
{
  DBG_RX_EMPTY = 0U,
  DBG_RX_DATA = 1U,
  DBG_RX_OVERFLOW = 2U
};

enum
{
  DBG_TX_PENDING = 0U,
  DBG_TX_SUCCESS = 1U,
  DBG_TX_FAILED = 2U
};

// 共享发送缓冲区与静态互斥量无需占用 FreeRTOS 堆空间。
static StaticSemaphore_t s_mutex_storage;
static SemaphoreHandle_t s_mutex;
static char s_message[DBG_MESSAGE_SIZE];
static StaticSemaphore_t s_tx_done_storage;
static SemaphoreHandle_t s_tx_done;

// 接收环形缓冲：中断写 head，控制台任务读 tail，空/满判断使用留一个空位的做法。
static volatile uint8_t s_rx_buffer[DBG_RX_BUFFER_SIZE];
static volatile uint8_t s_rx_head;
static volatile uint8_t s_rx_tail;
static volatile uint8_t s_rx_overflow;
static volatile uint8_t s_tx_result;
static volatile bool s_vofa_active;
static uint32_t s_normal_baud;

static void rx_push(uint8_t data)
{
  uint8_t next = (uint8_t)((s_rx_head + 1U) & DBG_RX_BUFFER_MASK);

  if (next != s_rx_tail)
  {
    s_rx_buffer[s_rx_head] = data;
    s_rx_head = next;
  }
  else
  {
    s_rx_overflow = 1U;
  }
}

static void notify_tx_result_from_isr(uint8_t result)
{
  BaseType_t higher_priority_woken = pdFALSE;

  s_tx_result = result;
  if (s_tx_done != NULL)
  {
    (void)xSemaphoreGiveFromISR(s_tx_done, &higher_priority_woken);
  }
  portYIELD_FROM_ISR(higher_priority_woken);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart == &huart2)
  {
    notify_tx_result_from_isr(DBG_TX_SUCCESS);
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart == &huart2)
  {
    notify_tx_result_from_isr(DBG_TX_FAILED);
  }
}

void Dbg_Init(void)
{
  // 多个任务可能首次同时调用，临界区保证互斥量和完成信号量只创建一次。
  taskENTER_CRITICAL();
  if (s_mutex == NULL)
  {
    s_normal_baud = huart2.Init.BaudRate;
    s_mutex = xSemaphoreCreateMutexStatic(&s_mutex_storage);
    s_tx_done = xSemaphoreCreateBinaryStatic(&s_tx_done_storage);
    // 控制台接收使用 RXNE 字节中断，发送使用 DMA 搬运。
    __HAL_UART_ENABLE_IT(&huart2, UART_IT_RXNE);
    __HAL_UART_ENABLE_IT(&huart2, UART_IT_ERR);
  }
  taskEXIT_CRITICAL();
}

uint8_t Dbg_ReadChar(uint8_t *ch)
{
  if (ch == NULL)
  {
    return DBG_RX_EMPTY;
  }

  // 发生溢出时丢失点可能在队尾多行之后。先丢弃积压字节，再让控制台丢到下一个换行，
  // 防止把丢字节前后的两段拼成一条有效的电机命令。
  if (s_rx_overflow != 0U)
  {
    taskENTER_CRITICAL();
    if (s_rx_overflow != 0U)
    {
      s_rx_tail = s_rx_head;
      s_rx_overflow = 0U;
      taskEXIT_CRITICAL();
      return DBG_RX_OVERFLOW;
    }
    taskEXIT_CRITICAL();
  }

  if (s_rx_head == s_rx_tail)
  {
    return DBG_RX_EMPTY;
  }

  *ch = s_rx_buffer[s_rx_tail];
  s_rx_tail = (uint8_t)((s_rx_tail + 1U) & DBG_RX_BUFFER_MASK);
  return DBG_RX_DATA;
}

void Dbg_UartIrqHandler(void)
{
  uint32_t isr = huart2.Instance->ISR;
  uint32_t error_flags = USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE;
  uint8_t data = 0U;

  if ((isr & (USART_ISR_RXNE | error_flags)) == 0U)
  {
    return;
  }

  if ((isr & USART_ISR_RXNE) != 0U)
  {
    data = (uint8_t)(huart2.Instance->RDR & 0xFFU);
  }

  if ((isr & error_flags) != 0U)
  {
    __HAL_UART_CLEAR_FLAG(&huart2, UART_CLEAR_PEF | UART_CLEAR_FEF |
                                    UART_CLEAR_NEF | UART_CLEAR_OREF);
    s_rx_overflow = 1U;
    return;
  }

  if ((isr & USART_ISR_RXNE) != 0U)
  {
    rx_push(data);
  }
}

// 调用方持有 s_mutex，直到 USART 的 TC 回调确认最后一个停止位已发送。
// DMA 搬完内存后移位寄存器仍可能在工作，不能在 DMA TC 就切波特率。
static bool transmit_locked(uint16_t length, uint32_t timeout_ms)
{
  (void)xSemaphoreTake(s_tx_done, 0U);
  s_tx_result = DBG_TX_PENDING;
  if (HAL_UART_Transmit_DMA(&huart2, (const uint8_t *)s_message, length) != HAL_OK)
  {
    return false;
  }
  if ((xSemaphoreTake(s_tx_done, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) ||
      (s_tx_result != DBG_TX_SUCCESS))
  {
    (void)HAL_UART_AbortTransmit(&huart2);
    return false;
  }
  return true;
}

bool Dbg_VofaActive(void)
{
  return s_vofa_active;
}

bool Dbg_SetVofaMode(bool enable)
{
  Dbg_Init();
  if (enable == s_vofa_active) { return true; }
  if (!s_mutex || !s_tx_done || !huart2.hdmatx ||
      xSemaphoreTake(s_mutex, portMAX_DELAY) != pdTRUE)
  {
    return false;
  }

  // 仅进入时在普通波特率确认。退出时高波特率侧只留下完整 CSV 行。
  if (enable)
  {
    static const char notice[] = "VOFA ON 921600 8N1 1000Hz, exit: tel vofa off\r\n";
    memcpy(s_message, notice, sizeof(notice) - 1U);
    if (!transmit_locked(sizeof(notice) - 1U, DBG_TX_TIMEOUT_MS))
    {
      (void)xSemaphoreGive(s_mutex);
      return false;
    }
  }

  // 复用现有句柄和 TX DMA。只暂停 USART2 接收中断，HAL 初始化等待期间
  // 仍允许 ADC、保护、编码器中断和系统时钟运行。
  __HAL_UART_DISABLE_IT(&huart2, UART_IT_RXNE);
  __HAL_UART_DISABLE_IT(&huart2, UART_IT_ERR);
  uint32_t old_baud = huart2.Init.BaudRate;
  huart2.Init.BaudRate = enable ? DBG_VOFA_BAUD : s_normal_baud;
  bool changed = (HAL_UART_Init(&huart2) == HAL_OK);
  if (changed)
  {
    s_vofa_active = enable;
  }
  else
  {
    // 切换失败时尝试恢复原速率，不能将软件模式提前置为成功。
    huart2.Init.BaudRate = old_baud;
    (void)HAL_UART_Init(&huart2);
  }

  // 清掉前一速率的 CR/LF 尾字节以及切换期间的残帧，防止两条命令拼接。
  __HAL_UART_SEND_REQ(&huart2, UART_RXDATA_FLUSH_REQUEST);
  __HAL_UART_CLEAR_FLAG(&huart2, UART_CLEAR_PEF | UART_CLEAR_FEF |
                                  UART_CLEAR_NEF | UART_CLEAR_OREF);
  s_rx_tail = s_rx_head;
  s_rx_overflow = 0U;
  __HAL_UART_ENABLE_IT(&huart2, UART_IT_RXNE);
  __HAL_UART_ENABLE_IT(&huart2, UART_IT_ERR);
  (void)xSemaphoreGive(s_mutex);
  return changed;
}

static bool print_message(bool vofa, const char *fmt, va_list args)
{
  // 波形期间普通日志直接返回，电机任务无需等待波形 DMA。
  if ((fmt == NULL) || (vofa != s_vofa_active)) { return false; }
  if (s_mutex == NULL) { Dbg_Init(); }
  if (!s_mutex || !s_tx_done || !huart2.hdmatx ||
      xSemaphoreTake(s_mutex, vofa ? 0U : portMAX_DELAY) != pdTRUE)
  {
    return false;
  }

  bool sent = false;
  // 等待互斥量时可能已切换模式，拿锁后再检查一次。
  if (vofa == s_vofa_active)
  {
    int length = vsnprintf(s_message, sizeof(s_message), fmt, args);
    if (length > 0)
    {
      // 波形行必须完整。普通调试消息保留原来的截断行为。
      if ((size_t)length < sizeof(s_message))
        sent = transmit_locked((uint16_t)length, vofa ? DBG_VOFA_TIMEOUT_MS : DBG_TX_TIMEOUT_MS);
      else if (!vofa)
        sent = transmit_locked(sizeof(s_message) - 1U, DBG_TX_TIMEOUT_MS);
    }
  }
  (void)xSemaphoreGive(s_mutex);
  return sent;
}

void Dbg_Printf(const char *fmt, ...)
{
  va_list args;
  va_start(args, fmt);
  (void)print_message(false, fmt, args);
  va_end(args);
}

bool Dbg_VofaPrintf(const char *fmt, ...)
{
  va_list args;
  va_start(args, fmt);
  bool sent = print_message(true, fmt, args);
  va_end(args);
  return sent;
}

void Dbg_FormatFixed(char *buffer, size_t size, float value, uint8_t decimals)
{
  static const uint32_t scales[] = {1U, 10U, 100U, 1000U, 10000U, 100000U, 1000000U};
  uint32_t scale;
  uint32_t rounded;
  float scaled;
  const char *sign = signbit(value) ? "-" : "";

  if ((buffer == NULL) || (size == 0U))
  {
    return;
  }
  if (!isfinite(value))
  {
    // 特殊浮点值单独处理，避免转换成整数时产生未定义行为。
    const char *special = isnan(value) ? "nan" : "inf";
    if (isinf(value) && signbit(value))
    {
      special = "-inf";
    }
    (void)snprintf(buffer, size, "%s", special);
    return;
  }
  if (decimals >= (sizeof(scales) / sizeof(scales[0])))
  {
    (void)snprintf(buffer, size, "fmt");
    return;
  }

  scale = scales[decimals];
  // 先取绝对值并四舍五入，符号单独保存，以便保留负零。
  scaled = fabsf(value) * (float)scale + 0.5f;
  // 检查 uint32_t 转换上限，防止越界转换。
  if (scaled >= 4294967296.0f)
  {
    (void)snprintf(buffer, size, "ovf");
    return;
  }

  rounded = (uint32_t)scaled;
  // 1 kHz CSV 每帧有四个三位小数。常用的个位安培范围直接拆位，
  // 避免为每个数调用一次 snprintf，仍沿用上面的符号和四舍五入规则。
  if ((decimals == 3U) && (rounded < 10000U) && (size >= 7U))
  {
    char *p = buffer;
    if (*sign) { *p++ = '-'; }
    *p++ = (char)('0' + rounded / 1000U);
    *p++ = '.';
    *p++ = (char)('0' + rounded / 100U % 10U);
    *p++ = (char)('0' + rounded / 10U % 10U);
    *p++ = (char)('0' + rounded % 10U);
    *p = '\0';
    return;
  }
  if (decimals == 0U)
  {
    (void)snprintf(buffer, size, "%s%lu", sign, (unsigned long)rounded);
  }
  else
  {
    (void)snprintf(buffer, size, "%s%lu.%0*lu", sign,
                   (unsigned long)(rounded / scale), (int)decimals,
                   (unsigned long)(rounded % scale));
  }
}

const char *Dbg_FmtX2(float value)
{
  // 兼容接口使用轮换缓冲区，保存结果或跨任务使用时应由调用者提供缓冲区。
  static char buffers[DBG_LEGACY_BUFFERS][DBG_VALUE_SIZE];
  static uint8_t next;
  char *buffer;

  taskENTER_CRITICAL();
  buffer = buffers[next];
  next = (uint8_t)((next + 1U) % DBG_LEGACY_BUFFERS);
  taskEXIT_CRITICAL();

  Dbg_FormatFixed(buffer, DBG_VALUE_SIZE, value, 2U);
  return buffer;
}

const char *Dbg_FmtX1(float value)
{
  // 与 Dbg_FmtX2 分别维护缓冲区，避免两个接口互相覆盖。
  static char buffers[DBG_LEGACY_BUFFERS][DBG_VALUE_SIZE];
  static uint8_t next;
  char *buffer;

  taskENTER_CRITICAL();
  buffer = buffers[next];
  next = (uint8_t)((next + 1U) % DBG_LEGACY_BUFFERS);
  taskEXIT_CRITICAL();

  Dbg_FormatFixed(buffer, DBG_VALUE_SIZE, value, 1U);
  return buffer;
}
