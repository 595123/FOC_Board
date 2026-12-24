
#include "Key_Task.h"
#include "gpio.h"
#include "FreeRTOS.h"
#include "task.h"

#define BTN_SCAN_MS       20U //按键扫描周期ms
#define BTN_DEBOUNCE_N     2U //连续2次采样一致才认可
static uint8_t rawLast; //上一次原始采样,1为按下
static uint8_t sameCnt; //原始采样连续相同的次数
static uint8_t btnStable; //消抖后确认的稳定电平
static volatile uint32_t s_press_count = 0U;  //消抖确认的实体按键累计次数

static void    KEY_Init(void);
static uint8_t KeyScan(void);

void Key_Task(void *argument)
{
  (void)argument;
  KEY_Init();
  while (1)
  {
    if (KeyScan() != 0U) {//KeyScan只在消抖后的松开->按下的边沿返回1,硬件上由高电平到低电平
      s_press_count++;
    }
    vTaskDelay(pdMS_TO_TICKS(BTN_SCAN_MS));
  }
}

uint32_t Key_GetPressCount(void)
{
  return s_press_count;
}

static void KEY_Init(void)
{
    uint8_t initialRaw = (HAL_GPIO_ReadPin(User_Key_GPIO_Port, User_Key_Pin) == GPIO_PIN_RESET) ? 1U : 0U;
    rawLast = initialRaw;
    sameCnt = 0U;
    btnStable = initialRaw;
}

static uint8_t KeyScan(void)
{
    uint8_t raw = (HAL_GPIO_ReadPin(User_Key_GPIO_Port, User_Key_Pin) == GPIO_PIN_RESET) ? 1U : 0U;
    uint8_t event = 0U;
    if (raw == rawLast)
    {
        if (sameCnt < 255U)
        {
            sameCnt++;
        }
    }
    else
    {
        rawLast = raw;
        sameCnt = 1U;
    }
    if (sameCnt >= BTN_DEBOUNCE_N && raw != btnStable)//连续2次一致且与当前稳定电平不同,接受为新的稳定电平
    {
        btnStable = raw;
        if (btnStable == 1U)
        {
            event = 1U;//只在按下时上报一次
        }
    }
    return event;
}
