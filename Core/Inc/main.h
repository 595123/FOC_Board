#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32g4xx_hal.h"


void Error_Handler(void);


#define User_Key_Pin GPIO_PIN_13
#define User_Key_GPIO_Port GPIOC
#define LED_G_Pin GPIO_PIN_14
#define LED_G_GPIO_Port GPIOC
#define LED_R_Pin GPIO_PIN_15
#define LED_R_GPIO_Port GPIOC
#define enc_CSN_Pin GPIO_PIN_4
#define enc_CSN_GPIO_Port GPIOA
#define DRV_nFAULT_Pin GPIO_PIN_1
#define DRV_nFAULT_GPIO_Port GPIOB
#define DRV_nFAULT_EXTI_IRQn EXTI1_IRQn
#define DRV_EN_Pin GPIO_PIN_10
#define DRV_EN_GPIO_Port GPIOB
#define DRV_CAL_Pin GPIO_PIN_3
#define DRV_CAL_GPIO_Port GPIOB
#define ENC_CAL_Pin GPIO_PIN_7
#define ENC_CAL_GPIO_Port GPIOB



#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
