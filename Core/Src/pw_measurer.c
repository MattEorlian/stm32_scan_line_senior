#include "stm32f1xx_hal.h"

#include "pw_measurer.h"

#define IC_RISING_EDGE TIM_INPUTCHANNELPOLARITY_RISING
#define IC_FALLING_EDGE TIM_INPUTCHANNELPOLARITY_FALLING
#define IC_BOTH_EDGE TIM_INPUTCHANNELPOLARITY_BOTHEDGE

typedef uint32_t tick_int;

static void IC_SwitchEdge(TIM_HandleTypeDef* htim,uint32_t Channel,uint32_t pol)
{
    if(!htim) return;
    __HAL_TIM_SET_CAPTUREPOLARITY(htim,Channel,pol);
}

int PWMeasurer_Init(PWMeasurer* dst,enum PWMeasurer_Polarity Pol,TIM_HandleTypeDef* htim,uint32_t Channel)
{
    if(!dst || !htim) return 0;
    dst->htim = htim;
    dst->channel = Channel;
    
    dst->polarity = Pol;

    dst->pw_result = 0;
    dst->is_busy = 0;
    dst->data_ready = 0;
    dst->overflow = 0;
    // dst->last_ccr = __HAL_TIM_GET_AUTORELOAD(htim) + 1;

    HAL_TIM_IC_Start_IT(htim,Channel);
    __HAL_TIM_ENABLE_IT(htim,TIM_IT_UPDATE);

    IC_SwitchEdge(dst->htim,dst->channel,
    dst->polarity == PWMeasurer_HIGH ? IC_RISING_EDGE : IC_FALLING_EDGE);
    return 1;
}

static uint32_t activeCH(uint32_t ch)
{
    switch (ch)
    {
    case TIM_CHANNEL_1: return HAL_TIM_ACTIVE_CHANNEL_1;
    case TIM_CHANNEL_2: return HAL_TIM_ACTIVE_CHANNEL_2;
    case TIM_CHANNEL_3: return HAL_TIM_ACTIVE_CHANNEL_3;
    case TIM_CHANNEL_4: return HAL_TIM_ACTIVE_CHANNEL_4;
    default: return HAL_TIM_ACTIVE_CHANNEL_CLEARED;
    }
}

int PWMeasurer_IC_CaptureCallback_Embedded(PWMeasurer* obj,TIM_HandleTypeDef* htim)
{
    if(!obj || !htim || obj->htim != htim || !(activeCH(obj->channel) & htim->Channel))
        return 0;
    if(!obj->is_busy)
    {
        obj->last_ccr = HAL_TIM_ReadCapturedValue(obj->htim,obj->channel);
        obj->overflow = 0;
        obj->pw_result = 0;
        obj->is_busy = 1;
        obj->data_ready = 0;

        IC_SwitchEdge(obj->htim,obj->channel,
        obj->polarity == PWMeasurer_HIGH ? IC_FALLING_EDGE : IC_RISING_EDGE);
        return 1;
    }
    else
    {
        tick_int cur_ccr = HAL_TIM_ReadCapturedValue(obj->htim,obj->channel);
        tick_int arr = __HAL_TIM_GET_AUTORELOAD(obj->htim);
        obj->pw_result = (cur_ccr - obj->last_ccr) + (arr + 1) * obj->overflow;//计算结果
        
        obj->overflow = 0;
        obj->is_busy = 0;
        obj->data_ready = 1;

        IC_SwitchEdge(obj->htim,obj->channel,
        obj->polarity == PWMeasurer_HIGH ? IC_RISING_EDGE : IC_FALLING_EDGE);
        return 1;
    }
}

int PWMeasurer_PeriodElapsedCallback_Embedded(PWMeasurer* obj,TIM_HandleTypeDef* htim)
{
    if(!obj || !htim || obj->htim != htim) return 0;
    obj->overflow++;
    return 1;
}

int PWMeasurer_IsOk(PWMeasurer* obj)//数据是否可供读取
{
    if(!obj || !obj->data_ready) return 0;
    return 1;
}

uint32_t PWMeasurer_GetPWTick(PWMeasurer* obj)//读取pw值，单位为当前计时器的tick，具体时长自己计算
{
    if(PWMeasurer_IsOk(obj)) return obj->pw_result;
    return 0;
}

int PWMeasurer_Reset(PWMeasurer* obj)//重置各种状态机，重新开始接收
{
    if(!obj || !obj->htim) return 0;
    obj->data_ready = 0;
    obj->is_busy = 0;
    obj->overflow = 0;
    obj->pw_result = 0;
    
    IC_SwitchEdge(obj->htim,obj->channel,
    obj->polarity == PWMeasurer_HIGH ? IC_RISING_EDGE : IC_FALLING_EDGE);
    return 1;
}


int PWMeasurer_IsBusy(PWMeasurer* obj)
{
    if(!obj) return 0;
    return obj->is_busy;
}
