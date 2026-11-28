#include "stm32f1xx_hal.h"

#include "hc_sr04.h"

static uint32_t s_cycles_per_us = 0;

static void DWT_Delay_Init(void)//ai generated
{
    // 1. 使能 DWT 外设
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    // 2. 清零周期计数器
    DWT->CYCCNT = 0;
    // 3. 使能周期计数器
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    
    // 4. 动态获取当前内核时钟（HCLK）并计算每微秒的周期数
    s_cycles_per_us = SystemCoreClock / 1000000U;
}

static void DWT_Delay_us(uint32_t us)//ai generated
{
    if (s_cycles_per_us == 0) return; // 防呆：未初始化直接退出
    
    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = us * s_cycles_per_us;
    
    // 利用无符号减法天然处理 32 位溢出回绕
    while ((DWT->CYCCNT - start) < ticks);
}

int HC_SR04_Init(HC_SR04Setting* dst,GPIO_TypeDef* Trig_gpiox,uint16_t Trig_gpio_pin,uint32_t timeout)//允许pw_measurer为NULL，表示暂未外接ic模块
{
    if(!dst || !Trig_gpiox) return 0;
    dst->trig_gpiox = Trig_gpiox;
    dst->trig_pin = Trig_gpio_pin;
    dst->timeout = timeout;
    dst->t_last_trigger = 0;
    dst->is_t_last_trigger_valid = 0;
    DWT_Delay_Init();
    return 1;
}

void HC_SR04_Trigger(HC_SR04Setting* obj)//发射超声波，包含HAL_Delay中断，耗时约2ms
{
    if(!obj || !obj->trig_gpiox) return;
    HAL_GPIO_WritePin(obj->trig_gpiox,obj->trig_pin,GPIO_PIN_SET);
    DWT_Delay_us(20);
    HAL_GPIO_WritePin(obj->trig_gpiox,obj->trig_pin,GPIO_PIN_RESET);
    obj->t_last_trigger = HAL_GetTick();
    obj->is_t_last_trigger_valid = 1;
}

int HC_SR04_IsTimeExpired(HC_SR04Setting* obj)//判断是否超时
{
    if(!obj || !obj->is_t_last_trigger_valid) return 0;
    uint32_t cur_t = HAL_GetTick();
    return cur_t - obj->t_last_trigger >= obj->timeout;
}

uint32_t HC_SR04_LastTriggerTime(HC_SR04Setting* obj)//单位ms
{
    if(!obj || !obj->is_t_last_trigger_valid) return 0;
    return obj->t_last_trigger;
}