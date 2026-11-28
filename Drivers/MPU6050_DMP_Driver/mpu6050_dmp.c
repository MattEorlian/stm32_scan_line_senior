#include "mpu6050_dmp.h"
#include <math.h>
#include "inv_mpu.h"
#include "inv_mpu_dmp_motion_driver.h"

#define q30  1073741824.0f

/* 陀螺仪方向矩阵（保持不变） */
static signed char gyro_orientation[9] = { 1, 0, 0,
                                           0, 1, 0,
                                           0, 0, 1 };

static unsigned short inv_row_2_scale(const signed char* row)
{
    unsigned short b;
    if      (row[0] > 0) b = 0;
    else if (row[0] < 0) b = 4;
    else if (row[1] > 0) b = 1;
    else if (row[1] < 0) b = 5;
    else if (row[2] > 0) b = 2;
    else if (row[2] < 0) b = 6;
    else                 b = 7;
    return b;
}

static unsigned short inv_orientation_matrix_to_scalar(const signed char* mtx)
{
    unsigned short s;
    s  = inv_row_2_scale(mtx);
    s |= inv_row_2_scale(mtx + 3) << 3;
    s |= inv_row_2_scale(mtx + 6) << 6;
    return s;
}

/* ============================================================
 * 自检校准
 * ============================================================ */
/* 自检得到的零偏暂存, 供固件装载/姿态方向设定之后再写一次。
 * dmp_set_gyro_bias() 会根据 dmp.orient 做轴向映射, 所以"方向设定完成后"
 * 再写一次才是最终正确的版本。 */
static long s_gyro_bias[3]  = {0, 0, 0};
static long s_accel_bias[3] = {0, 0, 0};
static int  s_bias_valid    = 0;

int MPU6050_DMP_Calibrate(MPU6050Setting* obj)
{
    if (!obj || !obj->i2c) return 0;

    long gyro[3], accel[3];
    int result = mpu_run_self_test(gyro, accel);
    if (result != 0x03) return 0;

    float sens;
    unsigned short accel_sens;

    mpu_get_gyro_sens(&sens);
    gyro[0] = (long)(gyro[0] * sens);
    gyro[1] = (long)(gyro[1] * sens);
    gyro[2] = (long)(gyro[2] * sens);

    mpu_get_accel_sens(&accel_sens);
    accel[0] *= accel_sens;
    accel[1] *= accel_sens;
    accel[2] *= accel_sens;

    /* 暂存, 稍后由 ApplyBias() 写入 DMP */
    s_gyro_bias[0]  = gyro[0];
    s_gyro_bias[1]  = gyro[1];
    s_gyro_bias[2]  = gyro[2];
    s_accel_bias[0] = accel[0];
    s_accel_bias[1] = accel[1];
    s_accel_bias[2] = accel[2];
    s_bias_valid    = 1;

    /* 立刻写一次(此时 orient 尚未设定, 仅对单位阵成立), 正式生效的是后面的 ApplyBias() */
    dmp_set_gyro_bias(s_gyro_bias);
    dmp_set_accel_bias(s_accel_bias);

    return 1;
}

/**
 * @brief 把暂存的自检零偏写入 DMP。
 * @note  dmp_set_gyro_bias() 的注释说明: 若开启了 DMP_FEATURE_GYRO_CAL,
 *        DMP 会在运行中自行重算并覆盖这里写入的值。本工程已关闭该功能,
 *        所以这里写入的零偏在整个运行期间保持不变。
 *        另: 零偏存放在 DMP 地址 0x3D0, 而固件镜像从 0x400 起, 二者不重叠,
 *        因此在固件装载前后写都安全。
 */
static void MPU6050_DMP_ApplyBias(void)
{
    if (!s_bias_valid) return;
    dmp_set_gyro_bias(s_gyro_bias);
    dmp_set_accel_bias(s_accel_bias);
}

/* ============================================================
 * DMP 初始化
 * ============================================================ */

 /**
  * @brief 
  * 
  * @param obj 
  * @return int 
  * @retval	0->done;else->error code
  */
int MPU6050_DMP_Init(MPU6050Setting* obj)
{
    if (!obj || !obj->is_initialized) return 11;

    /* 关键：确保 s_active_mpu 指向当前实例（mpu_init 内部要调 I2C） */
    /* 通过 mpu6050.c 提供的 extern 接口设置 */
    extern int MPU6050_AttachActive(MPU6050Setting* obj);
    MPU6050_AttachActive(obj);

    if (mpu_init() != 0)                                                    return 10;
    if (mpu_set_sensors(INV_XYZ_GYRO | INV_XYZ_ACCEL))                     return 1;
    if (mpu_configure_fifo(INV_XYZ_GYRO | INV_XYZ_ACCEL))                   return 2;
    if (mpu_set_sample_rate(DEFAULT_MPU_HZ))                               return 3;

    /* [FIX-1] 自检必须排在"装载 DMP 固件 / 配置 feature"之前。
     * mpu_run_self_test() -> get_st_biases() 内部会写 BIT_FIFO_RST|BIT_DMP_RST
     * (inv_mpu.c)，而 mpu_run_self_test() 的收尾只恢复 FSR/LPF/采样率/FIFO，
     * 不会重新 upload 固件、也不会重写 dmp_enable_feature() 写进 DMP 的 CFG_* 配置。
     * 原顺序是先 load firmware + enable_feature 再自检，等于把刚配好的 DMP 复位一次。
     * 这里改回官方参考实现(eMPL)的顺序：先自检取零偏，再装载固件。
     * 注意零偏寄存器在 0x3D0，固件镜像从 0x400 起，互不覆盖。 */
    if (!MPU6050_DMP_Calibrate(obj))                                        return 8;

    if (dmp_load_motion_driver_firmware())                                  return 4;
    if (dmp_set_orientation(inv_orientation_matrix_to_scalar(gyro_orientation))) return 5;

    /* [FIX-2] 保留 DMP_FEATURE_GYRO_CAL。
     * 曾经尝试过把它关掉(希望零偏变成"固定值、可外部补偿")，实测结果是
     * 零漂严重加剧 —— 说明上电自检那一次 1 秒的零偏估计并不够准，
     * 平时是靠 DMP 在运行中持续修正的。所以这里必须保留。
     * 代价是 dmp_set_gyro_bias() 写入的值可能在运行中被 DMP 覆盖，
     * 这是可接受的：DMP 的在线估计比自检的一次性估计更准。 */
    if (dmp_enable_feature(DMP_FEATURE_6X_LP_QUAT | DMP_FEATURE_TAP |
                           DMP_FEATURE_ANDROID_ORIENT |
                           DMP_FEATURE_SEND_RAW_ACCEL |
                           DMP_FEATURE_SEND_CAL_GYRO |
                           DMP_FEATURE_GYRO_CAL))                           return 6;

    if (dmp_set_fifo_rate(DEFAULT_MPU_HZ))                                  return 7;

    /* [FIX-3] 姿态方向已设定, 此时按正确的 orient 再把零偏写一遍(幂等) */
    MPU6050_DMP_ApplyBias();

    if (mpu_set_dmp_state(1))                                               return 9;

    return 0;
}

/* ============================================================
 * 读取姿态（读空 FIFO，只返回最新一包）
 * ============================================================ */
int MPU6050_DMP_GetData(MPU6050Setting* obj, float* pitch, float* roll, float* yaw)
{
    if (!obj || !obj->is_initialized || !pitch || !roll || !yaw) return 0;

    MPU6050_AttachActive(obj);

    short gyro[3], accel[3], sensors;
    unsigned long timestamp;
    unsigned char more = 0;
    long quat[4];
    float q0, q1, q2, q3;

    int got_any = 0;
    int iterations = 0;

    do {
        if (dmp_read_fifo(gyro, accel, quat, &timestamp, &sensors, &more)) {
            break;   /* FIFO 空或出错，退出 */
        }
        got_any = 1;

        if (sensors & INV_WXYZ_QUAT) {
            q0 = quat[0] / q30;
            q1 = quat[1] / q30;
            q2 = quat[2] / q30;
            q3 = quat[3] / q30;

            *pitch = asinf(-2 * q1 * q3 + 2 * q0 * q2) * 57.3f;
            *roll  = atan2f(2 * q2 * q3 + 2 * q0 * q1,
                            -2 * q1 * q1 - 2 * q2 * q2 + 1) * 57.3f;
            *yaw   = atan2f(2 * (q1 * q2 + q0 * q3),
                            q0 * q0 + q1 * q1 - q2 * q2 - q3 * q3) * 57.3f;
        }

        /* 安全上界：FIFO 32 包，给 2 倍余量防止异常循环 */
        if (++iterations > 64) break;
    } while (more);

    return got_any;
}