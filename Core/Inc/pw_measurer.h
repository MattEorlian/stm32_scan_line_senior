#pragma once

#include "stm32f1xx_hal.h"

typedef enum PWMeasurer_Polarity
{
    PWMeasurer_HIGH,
    PWMeasurer_LOW,
}PWMeasurer_Polarity;

typedef struct PWMeasurer
{
    //tim信息
    TIM_HandleTypeDef* htim;
    uint32_t channel;

    //
    PWMeasurer_Polarity polarity;//测量高电平还是低电平

    //不开放字段
    uint32_t last_ccr;
    uint32_t pw_result;//暂存测得的值
    int overflow;
    
    //状态标识
    uint8_t is_busy;//是否正在测量脉宽。用于中断测量模式
    uint8_t data_ready;//数据是否测量完成
}PWMeasurer;

int PWMeasurer_Init(PWMeasurer* dst,enum PWMeasurer_Polarity Pol,TIM_HandleTypeDef* htim,uint32_t Channel);
int PWMeasurer_IC_CaptureCallback_Embedded(PWMeasurer* obj,TIM_HandleTypeDef* htim);
int PWMeasurer_PeriodElapsedCallback_Embedded(PWMeasurer* obj,TIM_HandleTypeDef* htim);
int PWMeasurer_IsOk(PWMeasurer* obj);//数据是否可供读取
uint32_t PWMeasurer_GetPWTick(PWMeasurer* obj);//读取pw值，单位为当前计时器的tick，具体时长自己计算
int PWMeasurer_Reset(PWMeasurer* obj);//重置各种状态机，重新开始接收
int PWMeasurer_IsBusy(PWMeasurer* obj);
