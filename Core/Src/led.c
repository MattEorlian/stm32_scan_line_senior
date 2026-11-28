#include "main.h"
#include "stm32f1xx_hal.h"

#include "led.h"

int Led_Init(LedSetting* obj,GPIO_TypeDef* Gpiox,uint16_t Gpio_Pin,int isResetOn)//初始化led为熄灭状态
{
    if(!obj || !Gpiox) return 0;
    obj->gpiox = Gpiox;
    obj->gpio_pin = Gpio_Pin;
    obj->reset_on = isResetOn ? 1 : 0;
    Led_TurnOff(obj);
    return 1;
}

int Led_TurnOn(LedSetting* obj)//点亮led
{
    if(!obj) return 0;
    HAL_GPIO_WritePin(
        obj->gpiox,
        obj->gpio_pin,
        (obj->reset_on ? GPIO_PIN_RESET : GPIO_PIN_SET)
    );
    obj->is_on = 1;
    return 1;
}

int Led_TurnOff(LedSetting* obj)//熄灭led
{
    if(!obj) return 0;
    HAL_GPIO_WritePin(
        obj->gpiox,
        obj->gpio_pin,
        (obj->reset_on ? GPIO_PIN_SET : GPIO_PIN_RESET)
    );
    obj->is_on = 0;
    return 1;
}

int Led_Toggle(LedSetting* obj)//熄灭led
{
    if(!obj) return 0;
    HAL_GPIO_TogglePin(obj->gpiox,obj->gpio_pin);
    obj->is_on = !obj->is_on;
    return 1;
}

int Led_IsOn(LedSetting* obj)//询问led亮灭
{
    if(!obj) return 0;
    return obj->is_on;
}
