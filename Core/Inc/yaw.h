#pragma once

#include "stm32f1xx_hal.h"

#define YAW_MAX_SAMPLE 10

/*采取与spead measurer类似的队列平均思路 */

typedef struct DriftHandler_DataQueue
{
    float yaw_arr[YAW_MAX_SAMPLE];
    uint32_t tick_arr[YAW_MAX_SAMPLE];
    int front;
    int back;
    int max_size;//最大使用长度
    int N_elem;
}DriftHandler_DataQueue;


typedef struct DriftHandler
{
    DriftHandler_DataQueue queue;
    float delta_per_ms;//每毫秒偏移量
    const uint8_t* is_data_ready;
    const float* ptr_yaw;
}DriftHandler;