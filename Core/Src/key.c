#include "main.h"
#include "stm32f1xx_hal.h"

#include "key.h"

typedef uint32_t time_int;

int Key_Init(struct KeySetting* dst,GPIO_TypeDef* GPIOx,uint16_t GPIO_Pin,uint8_t ResetDown,uint32_t Proc_Inter)//初始化引脚当前信息；把old_proc_state初始化为当前值
{
    if(!dst) return 0;
    dst->GPIOx = GPIOx;
    dst->GPIO_Pin = GPIO_Pin;
    dst->old_proc_state = HAL_GPIO_ReadPin(GPIOx,GPIO_Pin);
    dst->old_proc_time = HAL_GetTick();
    dst->reset_down = ResetDown ? 1 : 0;
    dst->proc_inter = Proc_Inter;
    return 1;
}

int Key_ReadPin(struct KeySetting* key_gpio)//读取pin的GPIO信号，返回GPIO_PIN_SET或GPIO_PIN_RESET
{
    if(!key_gpio) return -1;
    return HAL_GPIO_ReadPin(key_gpio->GPIOx,key_gpio->GPIO_Pin);
}

int Key_Proc(struct KeySetting* key,GPIO_PinState checkState)//检查pin信号是否与checkState一致，并且只有与上一次proc不一致时才返回1；无需Delay即可消抖
{
    if(!key || !key->GPIOx) return 0;
    if(HAL_GetTick() - key->old_proc_time <= key->proc_inter) return 0;

    int p = Key_ReadPin(key);
    if(p == -1) return -1;
    
    int ret = p == checkState && p != key->old_proc_state;
    key->old_proc_state = (GPIO_PinState)p;
    key->old_proc_time = HAL_GetTick();
    return ret;
}

int Key_ProcDown(struct KeySetting* key)
{
    if(!key || !key->GPIOx) return 0;
    if(key->reset_down)
    {
        return Key_Proc(key,GPIO_PIN_RESET);
    }
    else return Key_Proc(key,GPIO_PIN_SET);
}

int Key_ProcUp(struct KeySetting* key)
{
    if(!key || !key->GPIOx) return 0;
    if(key->reset_down)
    {
        return Key_Proc(key,GPIO_PIN_SET);
    }
    else return Key_Proc(key,GPIO_PIN_RESET);
}
