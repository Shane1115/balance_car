#ifndef __MPU_H
#define __MPU_H

#include "main.h"

extern I2C_HandleTypeDef hi2c1;

#define MPU6050_ADDR   (0x68 << 1)  // HAL库使用8位地址
#define SMPLRT_DIV     0x19
#define PWR_MGMT_1     0x6B
#define PWR_MGMT_2     0x6C
#define MPU_CONFIG     0x1A
#define ACCEL_CONFIG   0x1C
#define GYRO_CONFIG    0x1B
#define ACCEL_XOUT_H   0x3B

// 与江科大标准库一致：±16g 量程下，1g = 32768/16 = 2048 LSB
#define ACCEL_SENSITIVITY  2048.0f
// 与江科大标准库一致：±2000°/s 量程下，1°/s = 32768/2000 = 16.4 LSB
#define GYRO_SENSITIVITY   16.4f

typedef struct {
    int16_t Accel_X, Accel_Y, Accel_Z;
    int16_t Gyro_X, Gyro_Y, Gyro_Z;
} MPU6050_Data;

void MPU6050_Init(void);
void MPU6050_Read(MPU6050_Data *d);
void MPU6050_CalibrateGyro(void);
void MPU6050_Process(void);

extern float AngleAcc;
extern float AngleGyro;
extern float Angle;
extern int num;
extern MPU6050_Data mpu_data;
/* 静止校准备得到的陀螺仪零偏，单位 °/s */
extern float GyroOffset_X, GyroOffset_Y, GyroOffset_Z;

#endif
