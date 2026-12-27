#ifndef __MPU_H
#define __MPU_H

#include "main.h"

extern I2C_HandleTypeDef hi2c1;

#define MPU6050_ADDR        (0x68 << 1)  // HAL库使用8位地址
#define SMPLRT_DIV          0x19
#define PWR_MGMT_1          0x6B
#define PWR_MGMT_2          0x6C
#define MPU_CONFIG          0x1A
#define ACCEL_CONFIG        0x1C
#define GYRO_CONFIG         0x1B
#define ACCEL_XOUT_H        0x3B

/* 寄存器配置与江科大标准库 MPU6050_Init 逐项一致：
   采样率分频 0x07（125Hz）、DLPF 0x00、陀螺仪 ±2000°/s（0x18）、加速度 ±16g（0x18）。
   角度换算由 main.c 中的 TIM4 中断完成（与标准库 main.c 相同），本模块只负责读写。 */

void MPU6050_Init(void);
void MPU6050_GetData(int16_t *AccX, int16_t *AccY, int16_t *AccZ,
                     int16_t *GyroX, int16_t *GyroY, int16_t *GyroZ);

#endif
