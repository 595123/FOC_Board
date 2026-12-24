#ifndef SIGNAL_FILTER_H
#define SIGNAL_FILTER_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

// 每个信号各自保存历史，用 {0} 初始化。
// initialized 清零后，下一次输入作为三个历史样本的共同初值。
typedef struct
{
  float samples[3];
  uint8_t next;
  uint8_t initialized;
} Median3Filter_t;

// 三点中值，用于抑制单次尖峰。
float Filter_Median3(Median3Filter_t *filter, float input);

// 三点圆周中值，输入和输出均为 [0, 360) 度。
// 比较样本间的最短圆周距离，处理 359 度与 0 度相邻的情况。
float Filter_Median3AngleDeg(Median3Filter_t *filter, float input);

// 一阶低通，alpha = elapsed_ms / (tau_ms + elapsed_ms)。
// tau_ms 为时间常数，数值越大，平滑越强且响应越慢。
// tau_ms <= 0 时直接输出 input，正时间常数下 elapsed_ms <= 0 时返回 previous。
float Filter_LowPass(float previous, float input, float elapsed_ms, float tau_ms);

// 按最短角度差进行一阶低通，输入和输出均为 [0, 360) 度。
float Filter_LowPassAngleDeg(float previous, float input, float elapsed_ms, float tau_ms);

#ifdef __cplusplus
}
#endif

#endif // SIGNAL_FILTER_H
