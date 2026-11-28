#pragma once

#include "main.h"
#include "stm32f1xx_hal.h"

typedef struct KeySetting//按键的GPIO配置
{
    GPIO_TypeDef* GPIOx;
    uint16_t GPIO_Pin;
    GPIO_PinState old_proc_state;//上一次状态
    uint32_t old_proc_time;//上一次时间
    uint32_t proc_inter;//轮询时间间隔
    uint8_t reset_down;//reset是否代表key down
}KeySetting;

int Key_Init(struct KeySetting* dst,GPIO_TypeDef* GPIOx,uint16_t GPIO_Pin,uint8_t ResetDown,uint32_t Proc_Inter);//初始化引脚当前信息；把old_proc_state初始化为当前值
int Key_ReadPin(struct KeySetting* key_gpio);//读取pin的GPIO信号，返回GPIO_PIN_SET或GPIO_PIN_RESET
int Key_Proc(struct KeySetting* key,GPIO_PinState checkState);//检查pin信号是否与checkState一致，并且只有与上一次proc不一致时才返回1
int Key_ProcDown(struct KeySetting* key);//检查pin信号是否为按下，只有与上一次proc不一致才返回1
int Key_ProcUp(struct KeySetting* key);//检查pin信号是否为弹起，只有与上一次proc不一致才返回1
