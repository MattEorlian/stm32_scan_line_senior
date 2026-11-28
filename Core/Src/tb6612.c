#include "main.h"
#include "stm32f1xx.h"

#include "tb6612.h"

#define IN_0 GPIO_PIN_RESET
#define IN_1 GPIO_PIN_SET

//静态函数声明

static int TB6612_SetIN_1(struct TB6612Setting* obj,GPIO_PinState val);//设置IN_1输入的值

static int TB6612_SetIN_2(struct TB6612Setting* obj,GPIO_PinState val);//设置IN_2输入的值


//函数定义
int TB6612_Init(struct TB6612Setting* dst,
    TIM_HandleTypeDef* Htim,uint8_t Channel,
    GPIO_TypeDef* Gpiox_in1,uint16_t Pin_in1,
    GPIO_TypeDef* Gpiox_in2,uint16_t Pin_in2)//初始化TB6612_Setting结构体，并启动pwm，将电机设为空转
{
    if(!dst || !Htim || !Gpiox_in1 || !Gpiox_in2) return 0;
    
    dst->htim = Htim;
    dst->channel = Channel;
    dst->gpiox_in1 = Gpiox_in1;
    dst->gpiox_in2 = Gpiox_in2;
    dst->pin_in1 = Pin_in1;
    dst->pin_in2 = Pin_in2;

    HAL_TIM_PWM_Start(dst->htim,dst->channel);
    TB6612_SetIN_1(dst,IN_0);
    TB6612_SetIN_2(dst,IN_0);
    dst->stat = TB6612_NONE;
    return 1;
}

int TB6612_SetCCR(struct TB6612Setting* obj,int ccr)//设置pwm的占空比
{
    if(!obj || ccr < 0) return 0;

    __HAL_TIM_SET_COMPARE(obj->htim,obj->channel,ccr);
    return 1;
}

int TB6612_SetCCR_Percentage(struct TB6612Setting* obj,float p)//按照ARR的百分比设置CCR
{
    int arr = TB6612_ReadARR(obj);
    int ccr =  (int)(arr * p);

    if(p < 0.0f) return TB6612_SetCCR(obj,0);
    else if(p > 1.0f) return TB6612_SetCCR(obj,arr - 1);
    else return TB6612_SetCCR(obj,ccr);
}


int TB6612_ReadCCR(struct TB6612Setting* obj)//读取CCR,读取失败返回-1
{
    if(!obj) return -1;
    int ans;
    ans = (int)__HAL_TIM_GET_COMPARE(obj->htim, obj->channel);
    return ans;
}

int TB6612_ReadARR(struct TB6612Setting* obj)//读取ARR，读取失败返回-1
{
    if(!obj) return -1;
    int ans = (int)__HAL_TIM_GET_AUTORELOAD(obj->htim);
    return ans;
}

static int TB6612_SetIN_1(struct TB6612Setting* obj,GPIO_PinState val)//设置IN_1输入的值
{
    if(!obj) return 0;
    HAL_GPIO_WritePin(obj->gpiox_in1,obj->pin_in1,val);
    return 1;
}

static int TB6612_SetIN_2(struct TB6612Setting* obj,GPIO_PinState val)//设置IN_2输入的值
{
    if(!obj) return 0;
    HAL_GPIO_WritePin(obj->gpiox_in2,obj->pin_in2,val);
    return 1;
}

int TB6612_SetStat(struct TB6612Setting* obj, enum TB6612_Stat stat)//设置工作状态
{
    if(!obj) return 0;
    if(stat == obj->stat) return 1;
    switch (stat)
    {
    case TB6612_NONE:
        TB6612_SetIN_1(obj,IN_0);
        TB6612_SetIN_2(obj,IN_0);
        break;
    case TB6612_DIR_1:
        TB6612_SetIN_1(obj,IN_1);
        TB6612_SetIN_2(obj,IN_0);
        break;
    case TB6612_DIR_2:
        TB6612_SetIN_1(obj,IN_0);
        TB6612_SetIN_2(obj,IN_1);
        break;
    case TB6612_BREAK:
        TB6612_SetIN_1(obj,IN_1);
        TB6612_SetIN_2(obj,IN_1);
        break;
    default:
        return 0;
    }
    obj->stat = stat;
    return 1;
}

enum TB6612_Stat TB6612_GetStat(struct TB6612Setting* obj)
{
    if(!obj) return TB6612_NONE;
    return obj->stat;
}

int TB6612_SetStat_Protect(TB6612Setting* obj, enum TB6612_Stat stat,uint32_t t_delay)//带电流保护的SetStat，t_delay为保护时间(ms)
{
    if(!obj) return 0;
    if(stat == obj->stat) return 1;
    if((stat == TB6612_DIR_1 && obj->stat == TB6612_DIR_2)
    ||(stat == TB6612_DIR_2 && obj->stat == TB6612_DIR_1))
    {
        TB6612_SetStat(obj,TB6612_NONE);
        HAL_Delay(t_delay);
        TB6612_SetStat(obj,stat);
    }
    else TB6612_SetStat(obj,stat);
    return 1;
}
