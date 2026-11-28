#pragma once

#include "main.h"
#include "stm32f1xx_hal.h"

typedef struct LedSetting
{
    GPIO_TypeDef* gpiox;//gpio口
    uint16_t gpio_pin;//
    uint8_t reset_on;//标签，1代表RESET为点亮，否则SET为点亮
    uint8_t is_on;//是否为点亮状态
}LedSetting;

int Led_Init(LedSetting* obj,GPIO_TypeDef* Gpiox,uint16_t Gpio_Pin,int isResetOn);//初始化led为熄灭状态
int Led_TurnOn(LedSetting* obj);//点亮led
int Led_TurnOff(LedSetting* obj);//熄灭led
int Led_Toggle(LedSetting* obj);//翻转led
int Led_IsOn(LedSetting* obj);//询问led亮灭
