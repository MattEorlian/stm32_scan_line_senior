#ifndef __MPU6050_DMP_H
#define __MPU6050_DMP_H

#include "main.h"
#include "mpu6050.h"

/**
 * @brief DMP 初始化
 * @return 0 = 成功；非 0 = 失败在具体哪一步（1~10）
 */
int MPU6050_DMP_Init     (MPU6050Setting* obj);

/**
 * @brief 读取姿态角（内部读空 FIFO，只返回最新一包）
 * @param pitch/roll/yaw 输出姿态（度）
 * @return 1 = 成功读到至少一包；0 = FIFO 空或出错
 */
int MPU6050_DMP_GetData  (MPU6050Setting* obj, float* pitch, float* roll, float* yaw);

/**
 * @brief 加速度计/陀螺仪自检校准
 * @return 1 = 成功；0 = 失败
 */
int MPU6050_DMP_Calibrate(MPU6050Setting* obj);

#endif