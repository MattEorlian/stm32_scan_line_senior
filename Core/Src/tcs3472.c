#include "tcs3472.h"
#include "stm32f1xx_hal.h"

/* TCS34725 I2C 通信超时时间 (ms) */
#define TCS34725_I2C_TIMEOUT   100

/* 默认配置参数 */
#define TCS34725_INTEGRATIONTIME_DEFAULT   TCS34725_INTEGRATIONTIME_50MS
#define TCS34725_GAIN_DEFAULT              TCS34725_GAIN_1X

extern I2C_HandleTypeDef hi2c1;

/* ============================================================
 * 底层：寄存器读写
 * ============================================================ */

/**
 * @brief  写 TCS34725 寄存器
 * @param  reg  寄存器地址（不含 COMMAND_BIT）
 * @param  data 要写入的数据
 * @retval 1 成功，0 失败
 */
static uint8_t TCS34725_WriteReg(uint8_t reg, uint8_t data)
{
    uint8_t buf[2];
    buf[0] = TCS34725_COMMAND_BIT | reg;
    buf[1] = data;

    if (HAL_I2C_Master_Transmit(&hi2c1, TCS34725_ADDRESS,
                                buf, 2, TCS34725_I2C_TIMEOUT) != HAL_OK)
        return 0;
    return 1;
}

/**
 * @brief  读 TCS34725 寄存器（单字节）
 * @param  reg  寄存器地址（不含 COMMAND_BIT）
 * @param  pdata 读出数据指针
 * @retval 1 成功，0 失败
 */
static uint8_t TCS34725_ReadReg(uint8_t reg, uint8_t *pdata)
{
    uint8_t cmd = TCS34725_COMMAND_BIT | reg;

    /* 先写寄存器地址 */
    if (HAL_I2C_Master_Transmit(&hi2c1, TCS34725_ADDRESS,
                                &cmd, 1, TCS34725_I2C_TIMEOUT) != HAL_OK)
        return 0;

    /* 再读数据 */
    if (HAL_I2C_Master_Receive(&hi2c1, TCS34725_ADDRESS,
                               pdata, 1, TCS34725_I2C_TIMEOUT) != HAL_OK)
        return 0;
    return 1;
}

/**
 * @brief  读 TCS34725 16 位数据（连续两个寄存器，低字节在前）
 * @param  reg_low 低字节寄存器地址
 * @param  pdata  读出数据指针
 * @retval 1 成功，0 失败
 */
static uint8_t TCS34725_ReadReg16(uint8_t reg_low, uint16_t *pdata)
{
    uint8_t buf[2];
    uint8_t cmd = TCS34725_COMMAND_BIT | reg_low;

    if (HAL_I2C_Master_Transmit(&hi2c1, TCS34725_ADDRESS,
                                &cmd, 1, TCS34725_I2C_TIMEOUT) != HAL_OK)
        return 0;

    if (HAL_I2C_Master_Receive(&hi2c1, TCS34725_ADDRESS,
                               buf, 2, TCS34725_I2C_TIMEOUT) != HAL_OK)
        return 0;

    /* 低字节在前 */
    *pdata = ((uint16_t)buf[1] << 8) | buf[0];
    return 1;
}

/* ============================================================
 * 初始化
 * ============================================================ */

/**
 * @brief  初始化 TCS34725 颜色传感器
 * @retval 1 成功，0 失败
 */
uint8_t TCS34725_Init(void)
{
    uint8_t id = 0;

    /* 1. 检查器件 ID，验证 I2C 通信正常 */
    if (!TCS34725_ReadReg(TCS34725_ID, &id))
        return 0;

    /* TCS34725 的 ID 应为 0x44 (TCS34725) 或 0x4D (TCS34727) */
    if (id != 0x44 && id != 0x4D)
        return 0;

    /* 2. 上电 */
    if (!TCS34725_WriteReg(TCS34725_ENABLE, TCS34725_ENABLE_PON))
        return 0;
    HAL_Delay(3);

    /* 3. 使能 RGBC */
    if (!TCS34725_WriteReg(TCS34725_ENABLE,
                           TCS34725_ENABLE_PON | TCS34725_ENABLE_AEN))
        return 0;

    /* 4. 设置积分时间 */
    if (!TCS34725_WriteReg(TCS34725_ATIME, TCS34725_INTEGRATIONTIME_DEFAULT))
        return 0;

    /* 5. 设置增益 */
    if (!TCS34725_WriteReg(TCS34725_CONTROL, TCS34725_GAIN_DEFAULT))
        return 0;

    return 1;
}

/* ============================================================
 * 数据读取
 * ============================================================ */

/**
 * @brief  读取 RGB + Clear 原始数据
 * @param  rgbc 输出数据结构指针
 * @retval 1 成功，0 失败
 * @note   CGATAL 和 CGATAL 各 16 位，连续读取
 */
uint8_t TCS34725_GetRawData(COLOR_RGBC *rgbc)
{
    if (!rgbc) return 0;

    /* 检查 RGBC 数据是否有效 */
    uint8_t status = 0;
    if (!TCS34725_ReadReg(TCS34725_STATUS, &status))
        return 0;

    if (!(status & TCS34725_STATUS_AVALID))
        return 0;   // 数据尚未就绪

    /* 读取四个通道 */
    if (!TCS34725_ReadReg16(TCS34725_CDATAL, &rgbc->c)) return 0;
    if (!TCS34725_ReadReg16(TCS34725_RDATAL, &rgbc->r)) return 0;
    if (!TCS34725_ReadReg16(TCS34725_GDATAL, &rgbc->g)) return 0;
    if (!TCS34725_ReadReg16(TCS34725_BDATAL, &rgbc->b)) return 0;

    return 1;
}

/* ============================================================
 * 颜色换算
 * ============================================================ */

/**
 * @brief  归一化 RGB 值（消除光照强度影响）
 * @param  Rgb 颜色数据指针（原地修改）
 * @note   R' = R * 255 / C，得到 0~255 的相对值
 */
void RGB_normalize(COLOR_RGBC *Rgb)
{
    if (!Rgb) return;
    if (Rgb->c == 0) return;   // 防止除零错误

    Rgb->r = (Rgb->r * 255) / Rgb->c;
    Rgb->g = (Rgb->g * 255) / Rgb->c;
    Rgb->b = (Rgb->b * 255) / Rgb->c;
}

/**
 * @brief  RGB 转 HSL 颜色空间
 * @param  Rgb RGB 颜色数据指针
 * @param  Hsl HSL 颜色数据指针（输出）
 */
void RGBtoHSL(COLOR_RGBC *Rgb, COLOR_HSL *Hsl)
{
    if (!Rgb || !Hsl) return;

    /* 防止除零错误 */
    if (Rgb->c == 0)
    {
        Hsl->h = 0;
        Hsl->s = 0;
        Hsl->l = 0;
        return;
    }

    uint8_t r, g, b;
    uint8_t maxVal, minVal, difVal;

    /* 归一化到 0~100 */
    r = Rgb->r * 100 / Rgb->c;
    g = Rgb->g * 100 / Rgb->c;
    b = Rgb->b * 100 / Rgb->c;

    /* 求最大、最小值 */
    maxVal = r;
    if (g > maxVal) maxVal = g;
    if (b > maxVal) maxVal = b;

    minVal = r;
    if (g < minVal) minVal = g;
    if (b < minVal) minVal = b;

    difVal = maxVal - minVal;

    /* 亮度 L = (max + min) / 2 */
    Hsl->l = (maxVal + minVal) * 100 / 200;

    /* 饱和度 S */
    if (difVal == 0)
    {
        Hsl->h = 0;
        Hsl->s = 0;
    }
    else
    {
        if (Hsl->l < 50)
            Hsl->s = difVal * 100 / (maxVal + minVal);
        else
            Hsl->s = difVal * 100 / (200 - (maxVal + minVal));
    }

    /* 色相 H */
    if (difVal == 0)
    {
        Hsl->h = 0;
    }
    else if (maxVal == r)
    {
        Hsl->h = (uint16_t)(60 * (g - b) / difVal + 360) % 360;
    }
    else if (maxVal == g)
    {
        Hsl->h = (uint16_t)(60 * (b - r) / difVal + 120);
    }
    else
    {
        Hsl->h = (uint16_t)(60 * (r - g) / difVal + 240);
    }
}
