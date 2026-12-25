// MT6835 Rev1.3 第 7.6 节定义 SPI 帧，第 9.2 节定义自校准流程。
#include "MT6835.h"
#include "main.h"
#include "spi.h"
#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"
#include <stddef.h>

#define MT6835_CMD_READ_REG   0x30U
#define MT6835_CMD_WRITE_REG  0x60U
#define MT6835_CMD_READ_ANGLE 0xA0U
#define MT6835_REG_ANGLE      0x003U
#define MT6835_MAX_ADDRESS    0xFFFU
#define MT6835_TIMEOUT_MS     20U
#define MT6835_ANGLE_FRAME_LEN 6U

static StaticSemaphore_t s_spi_mutex_storage;
static SemaphoreHandle_t s_spi_mutex;

// 角度 DMA 扫描使用的固定发送帧和接收缓冲，同一时刻只允许一帧在途。
static const uint8_t s_angle_tx_frame[MT6835_ANGLE_FRAME_LEN] = {
  MT6835_CMD_READ_ANGLE, (uint8_t)MT6835_REG_ANGLE, 0U, 0U, 0U, 0U
};
static uint8_t s_angle_rx_frame[MT6835_ANGLE_FRAME_LEN];
static volatile uint8_t s_dma_busy;
static volatile uint32_t s_dma_start_cycles;
static volatile uint8_t s_bus_paused;
static volatile uint8_t s_dma_stream_enabled;
static MT6835_DmaCallback_t s_dma_callback;

static uint8_t lock_spi(void)
{
  //静态分配且只初始化一次，编码器任务和校准任务都可作为首个调用者。
  //递归锁允许 SetAutoCalFreq() 在整个读改写期间持有同一个锁
  taskENTER_CRITICAL();
  if (s_spi_mutex == NULL)
  {
    s_spi_mutex = xSemaphoreCreateRecursiveMutexStatic(&s_spi_mutex_storage);
  }
  taskEXIT_CRITICAL();

  if (s_spi_mutex == NULL)
  {
    return 0U;
  }
  return (xSemaphoreTakeRecursive(s_spi_mutex, pdMS_TO_TICKS(MT6835_TIMEOUT_MS)) == pdTRUE) ? 1U : 0U;
}

static uint8_t wait_dma_idle(void)
{
  uint32_t start = HAL_GetTick();

  // 正常一帧 6 字节约 4.5 us，等待上限设为 2 ms，超时后本次寄存器访问失败。
  while (s_dma_busy != 0U)
  {
    if ((uint32_t)(HAL_GetTick() - start) >= 2U)
    {
      return 0U;
    }
  }
  return 1U;
}

// 任务访问 SPI 前暂停定时 DMA 扫描，并等待当前在途帧结束。
static uint8_t lock_bus(void)
{
  if (lock_spi() == 0U)
  {
    return 0U;
  }

  s_bus_paused = 1U;
  if (wait_dma_idle() == 0U)
  {
    s_bus_paused = 0U;
    (void)xSemaphoreGiveRecursive(s_spi_mutex);
    return 0U;
  }
  return 1U;
}

static void unlock_bus(void)
{
  s_bus_paused = 0U;
  (void)xSemaphoreGiveRecursive(s_spi_mutex);
}

static uint8_t transfer_frame(uint8_t *tx, uint8_t *rx, uint16_t length)
{
  HAL_StatusTypeDef result;

  if (lock_bus() == 0U)
  {
    return 0U;
  }

  // 从片选拉低到拉高是一个完整事务，传输失败也要释放片选与互斥量。
  HAL_GPIO_WritePin(enc_CSN_GPIO_Port, enc_CSN_Pin, GPIO_PIN_RESET);
  result = HAL_SPI_TransmitReceive(&hspi1, tx, rx, length, MT6835_TIMEOUT_MS);
  HAL_GPIO_WritePin(enc_CSN_GPIO_Port, enc_CSN_Pin, GPIO_PIN_SET);

  unlock_bus();
  return (result == HAL_OK) ? 1U : 0U;
}

//CRC-8，多项式 x^8+x^2+x+1，初值 0，按高位先入计算三个数据字节
static uint8_t angle_crc(const uint8_t *data)
{
  uint8_t crc = 0U;

  for (uint32_t byte = 0U; byte < 3U; byte++)
  {
    crc ^= data[byte];
    for (uint32_t bit = 0U; bit < 8U; bit++)
    {
      crc = ((crc & 0x80U) != 0U) ? (uint8_t)((crc << 1) ^ 0x07U) : (uint8_t)(crc << 1);
    }
  }
  return crc;
}

static void parse_angle_frame(const uint8_t *rx, MT6835_Sample_t *sample)
{
  // 21 位角度位于数据字段高位，最低三位是独立的状态标志。
  sample->angle21 = ((uint32_t)rx[2] << 13) | ((uint32_t)rx[3] << 5) | ((uint32_t)rx[4] >> 3);
  sample->status = rx[4] & 0x07U;
  sample->crc_ok = (angle_crc(&rx[2]) == rx[5]) ? 1U : 0U;
}

uint8_t MT6835_Read(MT6835_Sample_t *sample)
{
  // 两字节命令之后依次接收三个角度/状态字节和一个 CRC 字节。
  uint8_t tx[6] = {MT6835_CMD_READ_ANGLE, MT6835_REG_ANGLE, 0U, 0U, 0U, 0U};
  uint8_t rx[6] = {0U};

  if (sample == NULL)
  {
    return 0U;
  }
  if (transfer_frame(tx, rx, sizeof(tx)) == 0U)
  {
    return 0U;
  }

  parse_angle_frame(rx, sample);
  sample->start_cycles = 0U;
  return 1U;
}

uint8_t MT6835_StartDmaStream(MT6835_DmaCallback_t callback)
{
  if ((callback == NULL) || (hspi1.hdmarx == NULL) || (hspi1.hdmatx == NULL))
  {
    return 0U;
  }

  s_dma_callback = callback;
  s_dma_stream_enabled = 1U;
  return 1U;
}

void MT6835_DmaTick(void)
{
  HAL_StatusTypeDef result;

  // 任务正在访问 SPI 或上一帧尚未结束时本次定时采样跳过。
  if ((s_dma_stream_enabled == 0U) || (s_dma_callback == NULL) || (s_bus_paused != 0U))
  {
    return;
  }
  if (s_dma_busy != 0U)
  {
    s_dma_callback(0U, NULL);
    return;
  }

  s_dma_busy = 1U;
  s_dma_start_cycles = DWT->CYCCNT;
  HAL_GPIO_WritePin(enc_CSN_GPIO_Port, enc_CSN_Pin, GPIO_PIN_RESET);
  result = HAL_SPI_TransmitReceive_DMA(&hspi1, s_angle_tx_frame,
                                       s_angle_rx_frame, MT6835_ANGLE_FRAME_LEN);
  if (result != HAL_OK)
  {
    HAL_GPIO_WritePin(enc_CSN_GPIO_Port, enc_CSN_Pin, GPIO_PIN_SET);
    s_dma_busy = 0U;
    s_dma_callback(0U, NULL);
  }
}

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
  MT6835_Sample_t sample;

  if ((hspi->Instance != SPI1) || (s_dma_stream_enabled == 0U))
  {
    return;
  }

  HAL_GPIO_WritePin(enc_CSN_GPIO_Port, enc_CSN_Pin, GPIO_PIN_SET);
  parse_angle_frame(s_angle_rx_frame, &sample);
  sample.start_cycles = s_dma_start_cycles;
  s_dma_busy = 0U;
  if (s_dma_callback != NULL)
  {
    s_dma_callback(1U, &sample);
  }
}

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)
{
  if ((hspi->Instance != SPI1) || (s_dma_stream_enabled == 0U))
  {
    return;
  }

  HAL_GPIO_WritePin(enc_CSN_GPIO_Port, enc_CSN_Pin, GPIO_PIN_SET);
  s_dma_busy = 0U;
  if (s_dma_callback != NULL)
  {
    s_dma_callback(0U, NULL);
  }
}

float MT6835_AngleDeg(uint32_t angle21)
{
  return (float)angle21 * (360.0f / (float)MT6835_ANGLE_MAX);
}

uint8_t MT6835_ReadReg(uint16_t address, uint8_t *value)
{
  // 命令低四位放地址高位，第二字节放地址低位，第三字节接收寄存器值。
  uint8_t tx[3] = {(uint8_t)(MT6835_CMD_READ_REG | (address >> 8)), (uint8_t)address, 0U};
  uint8_t rx[3] = {0U};

  if ((value == NULL) || (address > MT6835_MAX_ADDRESS) ||
      (transfer_frame(tx, rx, sizeof(tx)) == 0U))
  {
    return 0U;
  }

  *value = rx[2];
  return 1U;
}

uint8_t MT6835_WriteReg(uint16_t address, uint8_t value)
{
  uint8_t tx[3] = {(uint8_t)(MT6835_CMD_WRITE_REG | (address >> 8)), (uint8_t)address, value};
  uint8_t rx[3] = {0U};

  if (address > MT6835_MAX_ADDRESS)
  {
    return 0U;
  }
  return transfer_frame(tx, rx, sizeof(tx));
}

uint8_t MT6835_SetAutoCalFreq(uint8_t code)
{
  uint8_t value;
  uint8_t result = 0U;

  if (code > 7U)
  {
    return 0U;
  }
  // 外层递归锁覆盖整个读改写过程，避免其他任务在两次事务间修改寄存器。
  if (lock_spi() == 0U)
  {
    return 0U;
  }

  if (MT6835_ReadReg(MT6835_REG_CAL_FREQ, &value) != 0U)
  {
    // 只替换频率字段，其余配置位保持原值。
    value = (uint8_t)((value & (uint8_t)~MT6835_CAL_FREQ_MASK) | (code << MT6835_CAL_FREQ_SHIFT));
    result = MT6835_WriteReg(MT6835_REG_CAL_FREQ, value);
  }

  (void)xSemaphoreGiveRecursive(s_spi_mutex);
  return result;
}

uint8_t MT6835_GetAutoCalFreq(uint8_t *code)
{
  uint8_t value;

  if ((code == NULL) || (MT6835_ReadReg(MT6835_REG_CAL_FREQ, &value) == 0U))
  {
    return 0U;
  }

  *code = (value & MT6835_CAL_FREQ_MASK) >> MT6835_CAL_FREQ_SHIFT;
  return 1U;
}

uint8_t MT6835_ReadCalStatus(uint8_t *status)
{
  uint8_t value;

  if ((status == NULL) || (MT6835_ReadReg(MT6835_REG_CAL_STATUS, &value) == 0U))
  {
    return 0U;
  }

  *status = (value >> MT6835_CAL_STATUS_SHIFT) & 0x03U;
  return 1U;
}

void MT6835_CalEnable(uint8_t enable)
{
  HAL_GPIO_WritePin(ENC_CAL_GPIO_Port, ENC_CAL_Pin, (enable != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

const char *MT6835_StatusStr(uint8_t status)
{
  static const char *const names[] = {
    "OK", "FAST", "WEAK", "FAST|WEAK", "UV", "FAST|UV", "WEAK|UV", "FAST|WEAK|UV"
  };
  return names[status & 0x07U];
}

const char *MT6835_CalStatusStr(uint8_t status)
{
  static const char *const names[] = {"IDLE", "RUN", "FAIL", "DONE"};
  return names[status & 0x03U];
}
