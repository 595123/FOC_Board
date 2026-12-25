#ifndef MT6835_H
#define MT6835_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

//SPI1，模式 3，PA4 软件片选，PB7 控制 CAL_EN
// 角度帧为 2 字节命令 + 3 字节角度/状态 + 1 字节 CRC
// 所有 SPI 接口在任务中调用，驱动内部保护完整的片选周期
#define MT6835_ANGLE_MAX          2097152UL
#define MT6835_REG_CAL_FREQ       0x00EU
#define MT6835_REG_CAL_STATUS     0x113U
#define MT6835_CAL_FREQ_MASK      0x70U
#define MT6835_CAL_FREQ_SHIFT     4U
#define MT6835_CAL_STATUS_SHIFT   6U

#define MT6835_STATUS_OVERSPEED   0x01U
#define MT6835_STATUS_WEAK_FIELD  0x02U
#define MT6835_STATUS_UNDERVOLT   0x04U

typedef enum
{
  MT6835_CAL_IDLE = 0,
  MT6835_CAL_RUNNING = 1,
  MT6835_CAL_FAILED = 2,
  MT6835_CAL_SUCCEEDED = 3
} MT6835_CalStatus_t;

typedef struct
{
  uint32_t angle21;  //0 ~ 2^21-1
  uint32_t start_cycles; // DMA 帧拉低 CS 时的 DWT 周期数，阻塞读取时为 0
  uint8_t status;    //STATUS[2:0]，可同时出现多个报警位
  uint8_t crc_ok;
} MT6835_Sample_t;

// 相邻位置的转角小于半圈。先做整数差，避免跨零时把一圈误认为速度尖峰。
static inline int32_t MT6835_DeltaCounts(uint32_t current, uint32_t previous)
{
  const int32_t turn = (int32_t)MT6835_ANGLE_MAX;
  int32_t delta = (int32_t)current - (int32_t)previous;
  if (delta > turn / 2) { delta -= turn; }
  else if (delta < -turn / 2) { delta += turn; }
  return delta;
}

// 扫描采样完成回调，在 SPI/DMA 中断上下文执行。
// transfer_ok 为 0 时表示 DMA 传输或 SPI 外设出错，sample 为 NULL。
typedef void (*MT6835_DmaCallback_t)(uint8_t transfer_ok, const MT6835_Sample_t *sample);

//返回 1 表示 SPI 传输成功，调用者继续检查 crc_ok 和 status
//返回 0 时保持调用者的输出参数原值
uint8_t MT6835_Read(MT6835_Sample_t *sample);

// 启动由外部定时器驱动的 DMA 角度采样。
// 初始化阶段调用一次，callback 在 DMA/SPI 中断中执行。
// 任务内的寄存器读写函数会自动暂停扫描，等当前 DMA 帧结束后再访问 SPI。
// 返回 0 表示回调为空或 SPI1 的 DMA 句柄未配置。
uint8_t MT6835_StartDmaStream(MT6835_DmaCallback_t callback);

// 由 10 kHz 定时器更新中断调用，在总线空闲时启动一帧 6 字节角度读取。
void MT6835_DmaTick(void);

float MT6835_AngleDeg(uint32_t angle21);
const char *MT6835_StatusStr(uint8_t status);

//地址为 12 位，返回 1 表示 SPI 传输成功
// 写寄存器的结果由调用者按需回读确认
uint8_t MT6835_ReadReg(uint16_t address, uint8_t *value);
uint8_t MT6835_WriteReg(uint16_t address, uint8_t value);
//Rev1.3 第 36 页，AUTO_CAL_FREQ[2:0] 位于 0x00E 的 bit6..4
//code 0~7 对应 [3200,6400)、[1600,3200)、...、[25,50) rpm
//读改写保留 GPIO_DS 和厂商保留位，设置仅修改寄存器
uint8_t MT6835_SetAutoCalFreq(uint8_t code);
uint8_t MT6835_GetAutoCalFreq(uint8_t *code);

//0x113[7:6] 描述本次上电期间的校准进程，掉电后的历史校准由 EEPROM 保存
uint8_t MT6835_ReadCalStatus(uint8_t *status);
void MT6835_CalEnable(uint8_t enable);
const char *MT6835_CalStatusStr(uint8_t status);

#ifdef __cplusplus
}
#endif

#endif //MT6835_H
