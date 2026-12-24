#include "Signal_filter.h"
#include <math.h>

static void push_sample(Median3Filter_t *filter, float input)
{
  // 首次采样填满窗口，避免启动时未采集的数据影响输出。
  if (filter->initialized == 0U)
  {
    filter->samples[0] = input;
    filter->samples[1] = input;
    filter->samples[2] = input;
    filter->next = 0U;
    filter->initialized = 1U;
    return;
  }

  // 环形写入始终替换最早的一个样本。
  filter->samples[filter->next] = input;
  filter->next = (uint8_t)((filter->next + 1U) % 3U);
}

static float median_of_three(float first, float second, float third)
{
  float temporary;

  // 先排列前两个值，再与第三个值比较，最终得到三者的中间值。
  if (first > second)
  {
    temporary = first;
    first = second;
    second = temporary;
  }
  if (second > third)
  {
    second = third;
  }
  if (first > second)
  {
    return first;
  }
  return second;
}

static float angle_difference(float angle, float reference)
{
  // 输入均在 [0, 360) 时，一次修正即可得到 [-180, 180] 度内的差值。
  float difference = angle - reference;

  if (difference > 180.0f)
  {
    difference -= 360.0f;
  }
  else if (difference < -180.0f)
  {
    difference += 360.0f;
  }
  return difference;
}

float Filter_Median3(Median3Filter_t *filter, float input)
{
  push_sample(filter, input);
  return median_of_three(filter->samples[0], filter->samples[1], filter->samples[2]);
}

float Filter_Median3AngleDeg(Median3Filter_t *filter, float input)
{
  float distance01;
  float distance02;
  float distance12;
  float minimum_cost;
  float cost;
  uint8_t best = 0U;

  push_sample(filter, input);
  distance01 = fabsf(angle_difference(filter->samples[0], filter->samples[1]));
  distance02 = fabsf(angle_difference(filter->samples[0], filter->samples[2]));
  distance12 = fabsf(angle_difference(filter->samples[1], filter->samples[2]));

  // 选择到另外两个样本的圆周距离之和最小的那个样本。
  // 相等时保留较早选择的下标，使结果稳定且沿用窗口中的真实采样值。
  minimum_cost = distance01 + distance02;
  cost = distance01 + distance12;
  if (cost < minimum_cost)
  {
    minimum_cost = cost;
    best = 1U;
  }
  cost = distance02 + distance12;
  if (cost < minimum_cost)
  {
    best = 2U;
  }
  return filter->samples[best];
}

float Filter_LowPass(float previous, float input, float elapsed_ms, float tau_ms)
{
  float alpha;

  if (tau_ms <= 0.0f)
  {
    return input;
  }
  if (elapsed_ms <= 0.0f)
  {
    return previous;
  }

  // 采用实际采样间隔计算系数，任务周期存在抖动时仍按经过时间滤波。
  alpha = elapsed_ms / (tau_ms + elapsed_ms);
  return previous + alpha * (input - previous);
}

float Filter_LowPassAngleDeg(float previous, float input, float elapsed_ms, float tau_ms)
{
  // 沿最短圆周差值滤波，再将结果折回 [0, 360) 度。
  float difference = angle_difference(input, previous);
  float angle = previous + Filter_LowPass(0.0f, difference, elapsed_ms, tau_ms);

  if (angle >= 360.0f)
  {
    angle -= 360.0f;
  }
  else if (angle < 0.0f)
  {
    angle += 360.0f;
  }
  return angle;
}
