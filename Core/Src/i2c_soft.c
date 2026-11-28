/**
* @file i2c_soft.c
* @brief 软件模拟 I2C 通信驱动（适用于任意 GPIO）;最高频率约166KHz
* @note 支持标准 I2C 起始、停止、字节发送等基本操作
* @warning 
*/

#include "stm32f1xx_hal.h"

#include "i2c_soft.h"

#define GPIO_PIN_HIGH GPIO_PIN_SET
#define GPIO_PIN_LOW GPIO_PIN_RESET

#define SETUP_DELAY 1 //延迟稳定时间(微秒)

static int is_dwt_init = 0;
static uint32_t dwt_cycle_per_us = 0;

/**
 * @brief verify parameters.
 * 
 * @param obj 
 * @return int 
 */
static inline int I2CSoft_Verify(I2CSoftSetting* obj)
{
    if(!obj || !obj->scl_gpiox || !obj->sda_gpiox) return 0;
    return 1;
}

/**
 * @brief No param checking. Be carefull.
 * 
 * @param Gpiox 
 * @param Gpio_pin mask code.
 */
static inline void GPIO_Reset(GPIO_TypeDef* Gpiox,uint16_t Gpio_pin)
{
    Gpiox->BSRR = ((uint32_t) Gpio_pin) << 16;
}

/**
 * @brief No param checking. Be carefull.
 * 
 * @param Gpiox 
 * @param Gpio_pin mask code.
 */
static inline void GPIO_Set(GPIO_TypeDef* Gpiox,uint16_t Gpio_pin)
{
    Gpiox->BSRR = (uint32_t) Gpio_pin;
}

/**
 * @brief 
 * @warning no param checking.
 * @param obj 
 */
static inline void SCL_High(I2CSoftSetting* obj)
{
    GPIO_Set(obj->scl_gpiox,obj->scl_gpio_pin);
}

/**
 * @brief 
 * @warning no param checking.
 * @param obj 
 */
static inline void SCL_Low(I2CSoftSetting* obj)
{
    GPIO_Reset(obj->scl_gpiox,obj->scl_gpio_pin);
}

/**
 * @brief 
 * @warning no param checking.
 * @param obj 
 */
static inline void SDA_High(I2CSoftSetting* obj)
{
    GPIO_Set(obj->sda_gpiox,obj->sda_gpio_pin);
}

/**
 * @brief 
 * @warning no param checking.
 * @param obj 
 */
static inline void SDA_Low(I2CSoftSetting* obj)
{
    GPIO_Reset(obj->sda_gpiox,obj->sda_gpio_pin);
}


/**
 * @brief 读取 SDA 引脚电平（用 IDR 寄存器，比 HAL_GPIO_ReadPin 快 10 倍）
 * @warning 无参数检查
 * @return 1 = 高电平，0 = 低电平
 */
static inline int SDA_Read(I2CSoftSetting* obj)
{
    return (obj->sda_gpiox->IDR & obj->sda_gpio_pin) ? 1 : 0;
}

static int DWT_Init()
{
    if(is_dwt_init) return 1;
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    dwt_cycle_per_us = SystemCoreClock / 1000000U;
    is_dwt_init = 1;
    return 1;
}

/**
 * @brief 使用DWT进行微秒级延时
 * @param us 延迟的时间(单位微秒)
 */
static void DWT_Delay(uint32_t us)
{
    if (us == 0) return;
    uint32_t start  = DWT->CYCCNT;
    uint32_t cycles = us * dwt_cycle_per_us;// 一次乘法，去掉除法
    while ((DWT->CYCCNT - start) < cycles);
}

/**
 * @brief 配置 GPIO 为开漏输出
 * @note  SCL 和 SDA 可能在不同端口，都要开时钟
 * @retval 1 成功，0 失败
 */
static int I2CSoft_GPIO_Config(I2CSoftSetting* obj)
{
    if (!obj || !obj->scl_gpiox || !obj->sda_gpiox) return 0;
    if (obj->t_window == 0) return 0;

    GPIO_InitTypeDef GPIO_InitStruct = {0};

    /* 1. 开时钟：A~G 全覆盖，可移植到所有 F103 封装 */
    if (obj->scl_gpiox == GPIOA || obj->sda_gpiox == GPIOA) __HAL_RCC_GPIOA_CLK_ENABLE();
    if (obj->scl_gpiox == GPIOB || obj->sda_gpiox == GPIOB) __HAL_RCC_GPIOB_CLK_ENABLE();
    if (obj->scl_gpiox == GPIOC || obj->sda_gpiox == GPIOC) __HAL_RCC_GPIOC_CLK_ENABLE();
    if (obj->scl_gpiox == GPIOD || obj->sda_gpiox == GPIOD) __HAL_RCC_GPIOD_CLK_ENABLE();
#ifdef GPIOE
    if (obj->scl_gpiox == GPIOE || obj->sda_gpiox == GPIOE) __HAL_RCC_GPIOE_CLK_ENABLE();
#endif
#ifdef GPIOF
    if (obj->scl_gpiox == GPIOF || obj->sda_gpiox == GPIOF) __HAL_RCC_GPIOF_CLK_ENABLE();
#endif
#ifdef GPIOG
    if (obj->scl_gpiox == GPIOG || obj->sda_gpiox == GPIOG) __HAL_RCC_GPIOG_CLK_ENABLE();
#endif

    /* 2. 配成开漏输出，无内部上下拉，用 HIGH 速度保证 400kHz 时序余量 */
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_OD;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;   // ← LOW 改 HIGH

    GPIO_InitStruct.Pin = obj->scl_gpio_pin;
    HAL_GPIO_Init(obj->scl_gpiox, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = obj->sda_gpio_pin;
    HAL_GPIO_Init(obj->sda_gpiox, &GPIO_InitStruct);

    return 1;
}

/**
 * @brief 初始化ICSoftSetting结构体，配置引脚
 * @retval 1表示成功,0表示失败
 */

int I2CSoft_Init(I2CSoftSetting* dst,
    GPIO_TypeDef* SCL_Gpiox,uint16_t SCL_Gpio_pin,
    GPIO_TypeDef* SDA_Gpiox,uint16_t SDA_Gpio_pin,
    uint32_t T_setup,uint32_t T_window)
{
    if(!dst || !SCL_Gpiox || !SDA_Gpiox) return 0;

    dst->scl_gpiox = SCL_Gpiox;
    dst->scl_gpio_pin = SCL_Gpio_pin;
    dst->sda_gpiox = SDA_Gpiox;
    dst->sda_gpio_pin = SDA_Gpio_pin;    

    dst->t_setup = T_setup;
    dst->t_window = T_window;
    
    if(!is_dwt_init) DWT_Init();
    if(!I2CSoft_GPIO_Config(dst)) return 0;

    //电平初始化
    SDA_High(dst);
    SCL_High(dst);
    return 1;
}

/**
 * @brief Start I2C Transmission Session
 * @note  时序：SDA 高 → SCL 高 → SDA 下降沿（起始）→ SCL 低
 * @param obj 
 * @return 1 成功，0 失败（参数非法）
 */
int I2CSoft_Start(I2CSoftSetting* obj)
{
    if (!I2CSoft_Verify(obj)) return 0;

    /* 1. 先保证总线空闲：SDA/SCL 均为高 */
    SDA_High(obj);
    SCL_High(obj);
    DWT_Delay(obj->t_setup);

    /* 2. START：SCL 高时 SDA 下降沿 */
    SDA_Low(obj);
    DWT_Delay(obj->t_setup);

    /* 3. SCL 拉低，占住总线，准备发送数据 */
    SCL_Low(obj);
    DWT_Delay(obj->t_setup);

    return 1;
}

/**
 * @brief Stop I2C Transmission Session
 * @note  时序：SCL 低、SDA 低 → SCL 高 → SDA 上升沿（停止）
 * @param obj 
 * @return 1->done;0->failed.
 */
int I2CSoft_End(I2CSoftSetting* obj)
{
    if (!I2CSoft_Verify(obj)) return 0;

    /* 1. 先把 SCL/SDA 都拉低（确保 STOP 前的已知态） */
    SCL_Low(obj);
    SDA_Low(obj);
    DWT_Delay(obj->t_setup);

    /* 2. SCL 拉高，SDA 保持低 */
    SCL_High(obj);
    DWT_Delay(obj->t_setup);

    /* 3. STOP：SCL 高时 SDA 上升沿 */
    SDA_High(obj);
    DWT_Delay(obj->t_setup);

    return 1;
}

/**
 * @brief No Verify version of "I2CSoft_TransmitByte".No I2C Start and end.
 * @param obj 
 * @param byte 
 * @return int 
 * @retval 1->ack;0->nack
 */
static inline int I2CSoft_TransmitByte_NoVerify(I2CSoftSetting* obj, uint8_t byte)
{
    for (int i = 0; i < 8; i++)
    {
        /* 在 SCL 低电平期间准备 SDA */
        if (byte & 0x80)
            SDA_High(obj);
        else
            SDA_Low(obj);
        DWT_Delay(obj->t_setup);

        //SCL 高电平，从机采样
        SCL_High(obj);
        DWT_Delay(obj->t_window);

        //SCL 拉低，为下一位做准备
        SCL_Low(obj);
        DWT_Delay(obj->t_setup);

        byte <<= 1;
    }

    // 第 9 个时钟，读 ACK 
    SDA_High(obj);
    DWT_Delay(obj->t_setup);

    SCL_High(obj);
    DWT_Delay(obj->t_window);

    //读ACK
    int ack = SDA_Read(obj);

    //SCL 拉低，结束这个字节
    SCL_Low(obj);
    DWT_Delay(obj->t_setup);

    return (ack == 0) ? 1 : 0;
}

/**
 * @brief 发送 1 字节并读取 ACK.No I2C Start and end.
 * @note  完整时序：8 位数据 MSB 先行，第 9 个时钟读取从机 ACK
 * @param obj 
 * @param byte 要发送的字节
 * @return 1 = 从机 ACK（接收成功），0 = NACK（失败）或参数非法
 */
int I2CSoft_TransmitByte(I2CSoftSetting* obj, uint8_t byte)
{
    if (!I2CSoft_Verify(obj)) return 0;
    else return I2CSoft_TransmitByte_NoVerify(obj,byte);
}

/**
 * @brief Transmit data. return when a NACK received.No I2C start and end
 * 
 * @param obj 
 * @param data data pointer
 * @param size_of_data data size
 * @return int 
 * @retval how many bytes have been sent successfully.
 */
int I2CSoft_Transmit(I2CSoftSetting* obj,const uint8_t* data,int size_of_data)
{
    if(!I2CSoft_Verify(obj) || !data || size_of_data <= 0) return 0;
    int cnt = 0;
    for(int i = 0;i < size_of_data;i++)
    {
        int ack = I2CSoft_TransmitByte_NoVerify(obj,data[i]);
        if(!ack) break;
        else cnt++;
    }
    return cnt;
}

