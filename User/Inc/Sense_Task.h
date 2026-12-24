#ifndef SENSE_TASK_H
#define SENSE_TASK_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>


#define SENSE_PERIOD_MS  50U
//PB2 为 NTC，PB11 为母线电压。ADC2 扫描顺序和 DMA 排列由 adc.c 配置
#define SENSE_VREF_V           3.3f
#define SENSE_VBUS_DIVIDER     11.0f
// 母线电压比例校正。当前遥测约为 24.53 V，万用表实测约为 24.25 V，
// 按 1.0233 × 24.25 / 24.53 重新换算为 1.0116。
// 更换电源、分压电阻或主板后，应使用万用表实测值重新校正。
#define SENSE_VBUS_CALIBRATION 1.0116f
#define SENSE_NTC_PULLUP_OHM   10000.0f
#define SENSE_NTC_R25_OHM      10000.0f
#define SENSE_NTC_BETA_K       3950.0f
// 三点中值之后的一阶低通时间常数，单位为 ms。
#define SENSE_VBUS_FILTER_TAU_MS 100.0f
#define SENSE_TEMP_FILTER_TAU_MS 500.0f

typedef struct
{
  float vbus_v;
  float temp_c;
  uint32_t errors;    // ADC 校准、DMA 启动和运行错误累计次数
  uint16_t raw_ntc;   // 最近一个 10 ms DMA 窗口的 NTC 平均码值
  uint16_t raw_vbus;  // 同一窗口的母线平均码值
  uint8_t ready;      // ADC/DMA 已正常启动且已完成首次采样
  uint8_t ntc_valid;  // 窗口内没有接近电源轨的样本，异常时保持上次温度
} Sense_Data_t;

// 在 TIM1 启动后、DRV 唤醒前启动 ADC2 保护采样。
void Sense_Init(void);
void Sense_Task(void *argument);

// 仅在任务上下文调用。data 为 NULL 时返回 false。
// data 非 NULL 时总会复制完整快照，便于读取错误计数和有效性标志。
// 返回 true 表示 ready 和 ntc_valid 均非零，母线电压与板温均有效。
bool Sense_GetData(Sense_Data_t *data);

// 兼容现有单字段读取接口。
float Sense_GetVbus_V(void);
float Sense_GetTemp_C(void);
uint16_t Sense_GetRawNtc(void);
uint16_t Sense_GetRawVbus(void);

#ifdef __cplusplus
}
#endif

#endif //SENSE_TASK_H
