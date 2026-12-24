#include "LED_R_Task.h"
#include "gpio.h"
#include "FreeRTOS.h"
#include "task.h"
#include "Sense_Task.h"
#include "Motor_Protection.h"
#include "motor_openloop.h"

//红灯常亮，表示采样数据无效
//红灯快闪，表示板级异常或保护停机
//红灯慢闪，表示母线电压正常

#define LED_R_FAST_MS  500U//红灯快闪周期(ms)
#define LED_R_SLOW_MS  1000U//红灯慢闪周期(ms)
static Sense_Data_t sense_data;

static uint8_t LED_R_GetStatus(void);
static void LED_Red(uint8_t i);

void LED_R_Task(void *argument) //红色LED闪烁任务
{
    (void)argument;
    while(1)
    {
        uint8_t status = LED_R_GetStatus();
        LED_Red(status);
    }
}

static uint8_t LED_R_GetStatus(void)
{
    bool sense_ok = Sense_GetData(&sense_data);
    uint8_t status = 0U;
    if(sense_ok == false)
    {
        status = 1;//红灯常亮，表示采样数据无效
    }
    else if ((Motor_Protection_BoardStatus() != MOTOR_OK) ||
             (Motor_Protection_Fault() != MOTOR_OK) || (g_ol_state == 3U))
    {
        status = 2U; // 板级异常或保护停机
    }
    else
    {
        status = 3U;
    }
    return status;
}

static void LED_Red(uint8_t i)
{
    if(i ==1)
    {
        HAL_GPIO_WritePin(LED_R_GPIO_Port, LED_R_Pin, GPIO_PIN_RESET);
        vTaskDelay(pdMS_TO_TICKS(LED_R_SLOW_MS));
    }
    else if(i == 2)
    {
        HAL_GPIO_WritePin(LED_R_GPIO_Port, LED_R_Pin, GPIO_PIN_SET);
        vTaskDelay(pdMS_TO_TICKS(LED_R_FAST_MS));
        HAL_GPIO_WritePin(LED_R_GPIO_Port, LED_R_Pin, GPIO_PIN_RESET);
        vTaskDelay(pdMS_TO_TICKS(LED_R_FAST_MS));
    }
    else
    {
        HAL_GPIO_WritePin(LED_R_GPIO_Port, LED_R_Pin, GPIO_PIN_SET);
        vTaskDelay(pdMS_TO_TICKS(LED_R_SLOW_MS));
        HAL_GPIO_WritePin(LED_R_GPIO_Port, LED_R_Pin, GPIO_PIN_RESET);
        vTaskDelay(pdMS_TO_TICKS(LED_R_FAST_MS));
    }
}