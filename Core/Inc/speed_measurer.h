#pragma once

#include "stm32f1xx_hal.h"

#define SPEED_MEASURER_MAX_SAMPLE 15

typedef struct SpeedMeasurer_DataQueue
{
    uint32_t arr[SPEED_MEASURER_MAX_SAMPLE];
    int front;
    int back;
    int max_size;//最大使用长度
    int N_elem;
}SpeedMeasurer_DataQueue;

typedef struct SpeedMeasurer
{
    //tim设置
    TIM_HandleTypeDef* htim;
    uint32_t channel;

    //ccr值存储位置
    SpeedMeasurer_DataQueue queue;//存储累次测得的间隔(单位为tick)

    //溢出处理
    uint32_t last_ccr;
    int overflow;//溢出计数
}SpeedMeasurer;

int SpeedMeasurer_Init(SpeedMeasurer* dst,TIM_HandleTypeDef* htim,uint32_t Channel,int N_sample);//N_sample代表保留多少个数据，不超过15
int SpeedMeasurer_IC_CaptureCallback_Embedded(TIM_HandleTypeDef* htim,SpeedMeasurer* obj);
int SpeedMeasurer_PeriodElapsedCallback_Embedded(TIM_HandleTypeDef* htim,SpeedMeasurer* obj);
uint32_t SpeedMeasurer_GetCCRAverage(SpeedMeasurer* obj);