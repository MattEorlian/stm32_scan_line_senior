#pragma once

#include "stm32f1xx_hal.h"

typedef struct I2CSoftSetting
{
    //引脚设置
    GPIO_TypeDef* scl_gpiox;
    uint16_t scl_gpio_pin;

    GPIO_TypeDef* sda_gpiox;
    uint16_t sda_gpio_pin;

    //其余信息
    uint32_t t_setup;//等待电平建立时间(us)
    uint32_t t_window;//窗口期长度(us)

}I2CSoftSetting;

int I2CSoft_Init(I2CSoftSetting* dst,
GPIO_TypeDef* SCL_Gpiox,uint16_t SCL_Gpio_pin,
GPIO_TypeDef* SDA_Gpiox,uint16_t SDA_Gpio_pin,
uint32_t T_setup,uint32_t T_window);

int I2CSoft_Start(I2CSoftSetting* obj);

int I2CSoft_End(I2CSoftSetting* obj);

int I2CSoft_TransmitByte(I2CSoftSetting* obj, uint8_t byte);

int I2CSoft_Transmit(I2CSoftSetting* obj,const uint8_t* data,int size_of_data);