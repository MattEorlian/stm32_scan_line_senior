#ifndef __MPU6050_H
#define __MPU6050_H

#include "main.h"

/* ============ 超时与重试 ============ */
#define MPU6050_I2C_FLAG_TIMEOUT   10    /* HAL 单次事务超时（ms） */
#define MPU6050_I2C_RETRY          3     /* I2C 失败重试次数 */
#define MPU6050_ADDRESS            0xD0  /* 8 位写地址（7 位 0x68 << 1） */

/* ============ 寄存器地址 ============ */
#define MPU6050REG_SMPLRT_DIV       0x19
#define MPU6050REG_CONFIG           0x1A
#define MPU6050REG_GYRO_CONFIG      0x1B
#define MPU6050REG_ACCEL_CONFIG     0x1C
#define MPU6050REG_FIFO_EN          0x23
#define MPU6050REG_INTBP_CFG        0x37
#define MPU6050REG_INT_EN           0x38
#define MPU6050REG_ACCEL_MEASURE    0x3B
#define MPU6050REG_TEMP_MEASURE     0x41
#define MPU6050REG_GYRO_MEASURE     0x43
#define MPU6050REG_USER_CTRL        0x6A
#define MPU6050REG_PWR_MGMT_1       0x6B
#define MPU6050REG_PWR_MGMT_2       0x6C
#define MPU6050REG_WHO_AM_I         0x75

/* ============ 时钟源 ============ */
#define MPU6050_CLOCK_INTERNAL      0x00
#define MPU6050_CLOCK_PLL_XGYRO     0x01
#define MPU6050_CLOCK_PLL_YGYRO     0x02
#define MPU6050_CLOCK_PLL_ZGYRO     0x03
#define MPU6050_CLOCK_PLL_EXT32K    0x04
#define MPU6050_CLOCK_PLL_EXT19M    0x05
#define MPU6050_CLOCK_KEEP_RESET    0x07

/* ============ 陀螺仪量程 ============ */
#define MPU6050_GYRO_FS_250         0x00
#define MPU6050_GYRO_FS_500         0x01
#define MPU6050_GYRO_FS_1000        0x02
#define MPU6050_GYRO_FS_2000        0x03

/* ============ 加速度计量程 ============ */
#define MPU6050_ACCEL_FS_2G         0x00
#define MPU6050_ACCEL_FS_4G         0x01
#define MPU6050_ACCEL_FS_8G         0x02
#define MPU6050_ACCEL_FS_16G        0x03

/* ============ 实例结构体 ============ */
typedef struct MPU6050Setting
{
    I2C_HandleTypeDef* i2c;             /* 底层 I2C 句柄 */
    uint8_t            addr;            /* 8 位写地址 */
    uint8_t            is_initialized;  /* 初始化成功标志 */
    uint8_t            last_error;      /* 最后一次错误码 */
} MPU6050Setting;

/* ============ 公开 OOP 接口 ============ */
int  MPU6050_Init      (MPU6050Setting* obj, I2C_HandleTypeDef* i2c, uint8_t addr);
int  MPU6050_ReadID    (MPU6050Setting* obj);
int  MPU6050_ReadAccel (MPU6050Setting* obj, int16_t* accelData);
int  MPU6050_ReadGyro  (MPU6050Setting* obj, int16_t* gyroData);
int  MPU6050_GetTemp   (MPU6050Setting* obj, float* Temperature);

/* ============ 供 inv_mpu.c 硬编码引用（必须保留） ============ */
uint8_t MPU6050_I2C_WriteRegister(unsigned char slave_addr, unsigned char reg_addr,
                                  unsigned short len, unsigned char* data_ptr);
uint8_t MPU6050_I2C_ReadRegister (unsigned char slave_addr, unsigned char reg_addr,
                                  unsigned short len, unsigned char* data_ptr);
int     get_tick_count(unsigned long* count);
int MPU6050_AttachActive(MPU6050Setting* obj);

#endif