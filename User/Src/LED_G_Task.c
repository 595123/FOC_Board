#include "LED_G_Task.h"
#include "gpio.h"
#include "FreeRTOS.h"
#include "task.h"

//先随便写的一个绿灯LED闪烁，后续可以根据需要修改

#define LED_G_FAST_MS  200U//绿灯快闪周期(ms)
#define LED_G_SLOW_MS  500U//绿灯慢闪周期(ms)

void LED_G_Task(void *argument)
{
    (void)argument;
    while(1)
    {
        HAL_GPIO_WritePin(LED_G_GPIO_Port,LED_G_Pin,GPIO_PIN_SET);
        vTaskDelay(pdMS_TO_TICKS(LED_G_SLOW_MS));
        HAL_GPIO_WritePin(LED_G_GPIO_Port,LED_G_Pin,GPIO_PIN_RESET);
        vTaskDelay(pdMS_TO_TICKS(LED_G_SLOW_MS));
        HAL_GPIO_WritePin(LED_G_GPIO_Port,LED_G_Pin,GPIO_PIN_SET);
        vTaskDelay(pdMS_TO_TICKS(LED_G_FAST_MS));
        HAL_GPIO_WritePin(LED_G_GPIO_Port,LED_G_Pin,GPIO_PIN_RESET);
        vTaskDelay(pdMS_TO_TICKS(LED_G_FAST_MS));
    }
}