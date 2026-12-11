#ifndef __MPU_H
#define __MPU_H

#include "main.h"

extern I2C_HandleTypeDef hi2c1;

#define MPU6050_ADDR   (0x68 << 1)  // HAL库使用8位地址
#define SMPLRT_DIV     0x19
#define PWR_MGMT_1     0x6B
#define ACCEL_CONFIG   0x1C
#define GYRO_CONFIG    0x1B
#define ACCEL_XOUT_H   0x3B

// ±2g 量程下，1g = 16384 LSB
#define ACCEL_SENSITIVITY  16384.0f
// ±250°/s 量程下，1°/s = 131 LSB
#define GYRO_SENSITIVITY   131.0f

typedef struct {
    int16_t Accel_X, Accel_Y, Accel_Z;
    int16_t Gyro_X, Gyro_Y, Gyro_Z;
} MPU6050_Data;

void MPU6050_Init(void);
void MPU6050_Read(MPU6050_Data *d);

#endif