#include "mpu6050.h"

/* 内部全局：inv_mpu.c 无法接收 obj 参数，靠这个指针找到当前实例 */
static MPU6050Setting* s_active_mpu = NULL;

/* ============================================================
 * 底层 I2C 读写（供 inv_mpu.c 使用）
 * 返回：0 = 成功，非 0 = 失败（inv_mpu 的约定）
 * ============================================================ */
uint8_t MPU6050_I2C_WriteRegister(unsigned char slave_addr, unsigned char reg_addr,
                                  unsigned short len, unsigned char* data_ptr)
{
    if (!s_active_mpu || !s_active_mpu->i2c || !data_ptr || len == 0) return 1;

    for (int retry = 0; retry < MPU6050_I2C_RETRY; retry++) {
        HAL_StatusTypeDef st = HAL_I2C_Mem_Write(s_active_mpu->i2c, slave_addr, reg_addr,
                                                 I2C_MEMADD_SIZE_8BIT, data_ptr, len,
                                                 MPU6050_I2C_FLAG_TIMEOUT);
        if (st == HAL_OK) return 0;

        /* 清错误标志，防止 HAL 状态机卡在 BUSY */
        __HAL_I2C_CLEAR_FLAG(s_active_mpu->i2c,
                             I2C_FLAG_BERR | I2C_FLAG_ARLO | I2C_FLAG_AF | I2C_FLAG_OVR);
        s_active_mpu->i2c->State     = HAL_I2C_STATE_READY;
        s_active_mpu->i2c->ErrorCode = HAL_I2C_ERROR_NONE;
        HAL_Delay(1);
    }
    return 1;
}

uint8_t MPU6050_I2C_ReadRegister(unsigned char slave_addr, unsigned char reg_addr,
                                 unsigned short len, unsigned char* data_ptr)
{
    if (!s_active_mpu || !s_active_mpu->i2c || !data_ptr || len == 0) return 1;

    for (int retry = 0; retry < MPU6050_I2C_RETRY; retry++) {
        HAL_StatusTypeDef st = HAL_I2C_Mem_Read(s_active_mpu->i2c, slave_addr, reg_addr,
                                                I2C_MEMADD_SIZE_8BIT, data_ptr, len,
                                                MPU6050_I2C_FLAG_TIMEOUT);
        if (st == HAL_OK) return 0;

        __HAL_I2C_CLEAR_FLAG(s_active_mpu->i2c,
                             I2C_FLAG_BERR | I2C_FLAG_ARLO | I2C_FLAG_AF | I2C_FLAG_OVR);
        s_active_mpu->i2c->State     = HAL_I2C_STATE_READY;
        s_active_mpu->i2c->ErrorCode = HAL_I2C_ERROR_NONE;
        HAL_Delay(1);
    }
    return 1;
}

int get_tick_count(unsigned long* count)
{
    if (!count) return 1;
    *count = HAL_GetTick();
    return 0;
}

/* ============================================================
 * 内部寄存器读写（统一用 obj->i2c）
 * ============================================================ */
static int MPU_WriteReg(MPU6050Setting* obj, uint8_t reg, uint8_t val)
{
    if (!obj || !obj->i2c) return 0;
    return HAL_I2C_Mem_Write(obj->i2c, obj->addr, reg, I2C_MEMADD_SIZE_8BIT,
                             &val, 1, MPU6050_I2C_FLAG_TIMEOUT) == HAL_OK ? 1 : 0;
}

static int MPU_ReadReg(MPU6050Setting* obj, uint8_t reg, uint8_t* buf, uint16_t size)
{
    if (!obj || !obj->i2c || !buf || size == 0) return 0;
    return HAL_I2C_Mem_Read(obj->i2c, obj->addr, reg, I2C_MEMADD_SIZE_8BIT,
                            buf, size, MPU6050_I2C_FLAG_TIMEOUT) == HAL_OK ? 1 : 0;
}

/* ============================================================
 * 寄存器配置函数
 * ============================================================ */
static void MPU_SetClockSource(MPU6050Setting* obj, uint8_t source)
{
    if (source > MPU6050_CLOCK_KEEP_RESET) return;
    uint8_t tmp = 0;
    if (!MPU_ReadReg(obj, MPU6050REG_PWR_MGMT_1, &tmp, 1)) return;
    tmp = (tmp & 0xF8) | source;
    MPU_WriteReg(obj, MPU6050REG_PWR_MGMT_1, tmp);
}

static void MPU_SetGyroFSR(MPU6050Setting* obj, uint8_t range)
{
    if (range > MPU6050_GYRO_FS_2000) return;
    MPU_WriteReg(obj, MPU6050REG_GYRO_CONFIG, range << 3);
}

static void MPU_SetAccelFSR(MPU6050Setting* obj, uint8_t range)
{
    if (range > MPU6050_ACCEL_FS_16G) return;
    MPU_WriteReg(obj, MPU6050REG_ACCEL_CONFIG, range << 3);
}

static void MPU_SetSleepEnabled(MPU6050Setting* obj, uint8_t enabled)
{
    uint8_t tmp = 0;
    if (!MPU_ReadReg(obj, MPU6050REG_PWR_MGMT_1, &tmp, 1)) return;
    tmp = (tmp & 0xBF) | ((enabled ? 1 : 0) << 6);
    MPU_WriteReg(obj, MPU6050REG_PWR_MGMT_1, tmp);
}

static void MPU_SetSampleRate(MPU6050Setting* obj, uint16_t rate)
{
    if (rate > 1000) rate = 1000;
    if (rate < 4)    rate = 4;
    MPU_WriteReg(obj, MPU6050REG_SMPLRT_DIV, (uint8_t)(1000 / rate - 1));
}

static void MPU_SetLowPassFilter(MPU6050Setting* obj, uint16_t pbfreq)
{
    uint8_t d = (pbfreq >= 188) ? 1 : (pbfreq >= 98) ? 2 :
                (pbfreq >= 42)  ? 3 : (pbfreq >= 20) ? 4 :
                (pbfreq >= 10)  ? 5 : 6;
    uint8_t tmp = 0;
    if (!MPU_ReadReg(obj, MPU6050REG_CONFIG, &tmp, 1)) return;
    MPU_WriteReg(obj, MPU6050REG_CONFIG, (tmp & 0xF8) | d);
}

static void MPU_SetDataReadyInt(MPU6050Setting* obj, uint8_t enabled)
{
    uint8_t tmp = 0;
    if (!MPU_ReadReg(obj, MPU6050REG_INT_EN, &tmp, 1)) return;
    MPU_WriteReg(obj, MPU6050REG_INT_EN, (tmp & 0xFE) | (enabled ? 1 : 0));
}

static void MPU_SetINTLevel(MPU6050Setting* obj, uint8_t level)
{
    uint8_t tmp = 0;
    if (!MPU_ReadReg(obj, MPU6050REG_INTBP_CFG, &tmp, 1)) return;
    tmp = level ? (tmp & 0x7F) : ((tmp & 0x7F) | 0x80);
    MPU_WriteReg(obj, MPU6050REG_INTBP_CFG, tmp);
}

static void MPU_SetI2CMasterMode(MPU6050Setting* obj, uint8_t enabled)
{
    uint8_t tmp = 0;
    if (!MPU_ReadReg(obj, MPU6050REG_USER_CTRL, &tmp, 1)) return;
    tmp = (tmp & 0xDF) | ((enabled ? 1 : 0) << 5);
    MPU_WriteReg(obj, MPU6050REG_USER_CTRL, tmp);
}

static void MPU_SetI2CBypass(MPU6050Setting* obj, uint8_t enabled)
{
    uint8_t tmp = 0;
    if (!MPU_ReadReg(obj, MPU6050REG_INTBP_CFG, &tmp, 1)) return;
    tmp = (tmp & 0xFD) | ((enabled ? 1 : 0) << 1);
    MPU_WriteReg(obj, MPU6050REG_INTBP_CFG, tmp);
}

static void MPU_Reset(MPU6050Setting* obj)
{
    MPU_WriteReg(obj, MPU6050REG_PWR_MGMT_1, 0x80);
}

int MPU6050_ReadID(MPU6050Setting* obj)
{
    if (!obj || !obj->i2c) return 0;
    uint8_t id = 0;
    if (!MPU_ReadReg(obj, MPU6050REG_WHO_AM_I, &id, 1)) return 0;
    return (id == 0x68) ? 1 : 0;
}

int MPU6050_ReadAccel(MPU6050Setting* obj, int16_t* accelData)
{
    if (!obj || !obj->i2c || !accelData) return 0;
    uint8_t buf[6] = {0};
    if (!MPU_ReadReg(obj, MPU6050REG_ACCEL_MEASURE, buf, 6)) return 0;
    accelData[0] = (int16_t)((buf[0] << 8) | buf[1]);
    accelData[1] = (int16_t)((buf[2] << 8) | buf[3]);
    accelData[2] = (int16_t)((buf[4] << 8) | buf[5]);
    return 1;
}

int MPU6050_ReadGyro(MPU6050Setting* obj, int16_t* gyroData)
{
    if (!obj || !obj->i2c || !gyroData) return 0;
    uint8_t buf[6] = {0};
    if (!MPU_ReadReg(obj, MPU6050REG_GYRO_MEASURE, buf, 6)) return 0;
    gyroData[0] = (int16_t)((buf[0] << 8) | buf[1]);
    gyroData[1] = (int16_t)((buf[2] << 8) | buf[3]);
    gyroData[2] = (int16_t)((buf[4] << 8) | buf[5]);
    return 1;
}

int MPU6050_GetTemp(MPU6050Setting* obj, float* Temperature)
{
    if (!obj || !obj->i2c || !Temperature) return 0;
    uint8_t buf[2] = {0};
    if (!MPU_ReadReg(obj, MPU6050REG_TEMP_MEASURE, buf, 2)) return 0;
    int16_t raw = (int16_t)((buf[0] << 8) | buf[1]);
    *Temperature = ((float)raw / 340.0f) + 36.53f;
    return 1;
}

/* ============================================================
 * 初始化（一步到位：字段设置 + 寄存器配置 + ID 检查）
 * ============================================================ */

 /**
  * @brief 
  * 
  * @param obj 
  * @param i2c 
  * @param addr 
  * @return int 
  * @retval 1->done;0->failed.
  */
int MPU6050_Init(MPU6050Setting* obj, I2C_HandleTypeDef* i2c, uint8_t addr)
{
    if (!obj || !i2c) return 0;

    obj->i2c            = i2c;
    obj->addr           = addr;
    obj->is_initialized = 0;
    obj->last_error     = 0;

    /* 设置全局活跃实例（inv_mpu.c 靠它拿 I2C 句柄） */
    s_active_mpu = obj;

    /* 上电复位 + 稳定延时 */
    MPU_Reset(obj);
    HAL_Delay(100);

    /* 基本寄存器配置 */
    MPU_SetSleepEnabled(obj, 0);
    MPU_SetClockSource(obj, MPU6050_CLOCK_PLL_XGYRO);
    MPU_SetGyroFSR(obj, MPU6050_GYRO_FS_2000);
    MPU_SetAccelFSR(obj, MPU6050_ACCEL_FS_16G);
    MPU_SetSampleRate(obj, 50);
    MPU_SetLowPassFilter(obj, 25);
    MPU_SetI2CMasterMode(obj, 0);
    MPU_SetI2CBypass(obj, 0);
    MPU_SetDataReadyInt(obj, 1);
    MPU_SetINTLevel(obj, 1);

    /* 读 ID 确认在线 */
    if (MPU6050_ReadID(obj) != 1) {
        obj->last_error = 1;
        return 0;
    }

    obj->is_initialized = 1;
    return 1;
}

/* 在 mpu6050.c 末尾加 */
int MPU6050_AttachActive(MPU6050Setting* obj)
{
    if (!obj) return 0;
    s_active_mpu = obj;
    return 1;
}

