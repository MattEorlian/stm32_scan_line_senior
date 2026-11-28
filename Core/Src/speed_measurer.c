#include "stm32f1xx_hal.h"

#include "speed_measurer.h"

#define MAX_SAMPLE SPEED_MEASURER_MAX_SAMPLE

typedef SpeedMeasurer_DataQueue DataQueue;

static int DataQueue_Init(DataQueue* obj,int Max_Size)
{
    if(!obj) return 0;
    if(Max_Size <= 0 || Max_Size > MAX_SAMPLE) return 0;

    obj->front = obj->back = -1;
    obj->max_size = Max_Size;
    obj->N_elem = 0;
    return 1;
}

static int DataQueue_Pop(DataQueue* obj)
{
    if(!obj || obj->N_elem <= 0) return 0;
    obj->front = (obj->front + 1) % obj->max_size;
    obj->N_elem--;
    if(obj->N_elem == 0) obj->front = obj->back = -1;
    return 1;
}

static int DataQueue_Push(DataQueue* obj,uint32_t data)
{
    if(!obj || obj->N_elem >= obj->max_size) return 0;
    if(obj->N_elem == 0)
    {
        obj->arr[0] = data;
        obj->front = obj->back = 0;
        obj->N_elem = 1;
        return 1;
    }

    obj->back = (obj->back + 1) % obj->max_size;
    obj->arr[obj->back] = data;
    obj->N_elem++;
    return 1;
}

static int DataQueue_Full(DataQueue* obj)
{
    if(!obj) return 0;
    return obj->N_elem >= obj->max_size;
}

// static uint32_t DataQueue_Front(DataQueue* obj)
// {
//     if(!obj || obj->N_elem <= 0) return 0;
//     return obj->arr[obj->front];
// }

// static uint32_t DataQueue_Back(DataQueue* obj)
// {
//     if(!obj || obj->N_elem <= 0) return 0;
//     return obj->arr[obj->back];
// }

int SpeedMeasurer_Init(SpeedMeasurer* dst,TIM_HandleTypeDef* htim,uint32_t Channel,int N_sample)
{
    if(!dst || !htim || N_sample <= 0 || N_sample > MAX_SAMPLE) return 0;
    dst->htim = htim;
    dst->channel = Channel;

    //样本队列
    DataQueue_Init(&dst->queue,N_sample);

    dst->last_ccr = __HAL_TIM_GET_AUTORELOAD(htim) + 1;
    dst->overflow = 0;

    HAL_TIM_IC_Start_IT(dst->htim,dst->channel);
    __HAL_TIM_ENABLE_IT(dst->htim,TIM_IT_UPDATE);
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

int SpeedMeasurer_IC_CaptureCallback_Embedded(TIM_HandleTypeDef* htim,SpeedMeasurer* obj)
{
    if(!htim || !obj || htim != obj->htim || !(htim->Channel & activeCH(obj->channel)))
    {
        return 0;
    }

    uint32_t ccr = HAL_TIM_ReadCapturedValue(obj->htim,obj->channel);
    uint32_t arr =  __HAL_TIM_GET_AUTORELOAD(obj->htim);

    if(obj->last_ccr > arr)
    {
        obj->last_ccr = ccr;
        return 1;
    }

    if(DataQueue_Full(&obj->queue)) DataQueue_Pop(&obj->queue);
    DataQueue_Push(&obj->queue,(ccr - obj->last_ccr) + obj->overflow * (arr + 1));

    obj->last_ccr = ccr;
    obj->overflow = 0;
    return 1;
}

int SpeedMeasurer_PeriodElapsedCallback_Embedded(TIM_HandleTypeDef* htim,SpeedMeasurer* obj)
{
    if(!htim || !obj || htim != obj->htim)
    {
        return 0;
    }

    obj->overflow++;
    return 1;
}

uint32_t SpeedMeasurer_GetCCRAverage(SpeedMeasurer* obj)
{
    if(!obj || obj->queue.N_elem == 0) return 0;
    uint32_t ans = 0;
    for(int i = obj->queue.front;;i = (i + 1) % obj->queue.max_size)
    {
        ans += obj->queue.arr[i];
        if(i == obj->queue.back) break;
    }
    ans /= obj->queue.N_elem;
    return ans;
}