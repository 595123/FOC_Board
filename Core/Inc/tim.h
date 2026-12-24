/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    tim.h
  * @brief   This file contains all the function prototypes for
  *          the tim.c file
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __TIM_H__
#define __TIM_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim7;

/* USER CODE BEGIN Private defines */
// TIM1 170 MHz、PSC=0，中心对齐的一个完整周期是 2*ARR 个计数。
#define TIM1_PWM_ARR             4250U
// ADC1 42.5 MHz，3 x (12.5 + 12.5) 个 ADC 周期 = 300 个 TIM1 计数。
#define TIM1_CURRENT_TRIGGER     (TIM1_PWM_ARR - 150U)
// 最大占空比 80%，最晚开通的下管从换相指令到触发仍有 700 计数（4.12 us）。
#define TIM1_PHASE_CCR_MAX       (TIM1_PWM_ARR * 4U / 5U)
#if TIM1_PHASE_CCR_MAX >= TIM1_CURRENT_TRIGGER || TIM1_CURRENT_TRIGGER >= TIM1_PWM_ARR
#error "Invalid TIM1 low-side current sampling window"
#endif

/* USER CODE END Private defines */

void MX_TIM1_Init(void);
void MX_TIM7_Init(void);

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

/* USER CODE BEGIN Prototypes */

/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __TIM_H__ */
