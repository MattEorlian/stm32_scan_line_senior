#pragma once

#include "main.h"
#include "stm32f1xx_hal.h"

#define TB6612_IN_0 GPIO_PIN_RESET
#define TB6612_IN_1 GPIO_PIN_SET

enum TB6612_Stat
{
    TB6612_NONE,//不工作，滑行
    TB6612_BREAK,//刹车
    TB6612_DIR_1,//正转
    TB6612_DIR_2//反转
};


typedef struct TB6612Setting//motor setting information
{
    TIM_HandleTypeDef* htim;//pwm tim
    uint8_t channel;//pwm channel
    
    //in1、in2
    GPIO_TypeDef* gpiox_in1;
    GPIO_TypeDef* gpiox_in2;
    uint16_t pin_in1;
    uint16_t pin_in2;

    //工作状态
    enum TB6612_Stat stat;
}TB6612Setting;


int TB6612_Init(struct TB6612Setting* dst,
    TIM_HandleTypeDef* Htim,uint8_t Channel,
    GPIO_TypeDef* Gpiox_in1,uint16_t Pin_in1,
    GPIO_TypeDef* Gpiox_in2,uint16_t Pin_in2);//初始化TB6612_Setting结构体


int TB6612_ReadCCR(struct TB6612Setting* obj);//读取CCR,读取失败返回-1
int TB6612_ReadARR(struct TB6612Setting* obj);//读取ARR，读取失败返回-1
int TB6612_SetCCR(struct TB6612Setting* obj,int ccr);//设置pwm的占空比
int TB6612_SetCCR_Percentage(struct TB6612Setting* obj,float p);//按照ARR的百分比设置CCR
int TB6612_SetStat(struct TB6612Setting* obj, enum TB6612_Stat stat);//设置工作状态
enum TB6612_Stat TB6612_GetStat(struct TB6612Setting* obj);
int TB6612_SetStat_Protect(TB6612Setting* obj, enum TB6612_Stat stat,uint32_t t_delay);//带电流保护的SetStat，t_delay为保护时间(ms)
