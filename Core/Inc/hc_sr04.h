#pragma once

typedef struct HC_SR04Setting
{
    //trig引脚
    GPIO_TypeDef* trig_gpiox;
    uint16_t trig_pin;

    //
    uint32_t t_last_trigger;//上一次发波时间(ms)
    uint8_t is_t_last_trigger_valid;
    uint32_t timeout;//超时时间(ms)
}HC_SR04Setting;

int HC_SR04_Init(HC_SR04Setting* dst,GPIO_TypeDef* Trig_gpiox,uint16_t Trig_gpio_pin,uint32_t timeout);
void HC_SR04_Trigger(HC_SR04Setting* obj);//发射超声波
int HC_SR04_IsTimeExpired(HC_SR04Setting* obj);//判断是否超时
uint32_t HC_SR04_LastTriggerTime(HC_SR04Setting* obj);//单位ms
