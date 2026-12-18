#include "main.h"
#include "mpu.h"
#include "oled.h"
#include <stdio.h>
#include <math.h>
#include "pid.h"
#include "key.h"

uint32_t last_time = 0;
int16_t Z;

MPU6050_Data mpu_data;
float AngleAcc;
float AngleGyro;
float Angle=0;
int num=0;

// 最简初始化：唤醒 + 设置量程
void MPU6050_Init(void) {
    uint8_t data;
    
    // 1. 唤醒设备（退出睡眠模式）
    data = 0x00;
    HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, PWR_MGMT_1, 1, &data, 1, 100);
    HAL_Delay(50);
    
    // 2. 设置采样率分频（可选，这里设为1kHz/(1+7)=125Hz）
    data = 0x07;
    HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, SMPLRT_DIV, 1, &data, 1, 100);
    
    // 3. 加速度量程 ±16g (灵敏度 2048 LSB/g)
    data = 0x18;
    HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, ACCEL_CONFIG, 1, &data, 1, 100);
    
    // 4. 陀螺仪量程 ±2000°/s (灵敏度 16.4 LSB/(°/s))
    data = 0x18;
    HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, GYRO_CONFIG, 1, &data, 1, 100);
}

// 读取原始数据（一次性连续读取14字节，效率最高）
void MPU6050_Read(MPU6050_Data *d) {
    uint8_t buf[14];
    // 从 0x3B 开始连续读 14 字节：加速度6 + 温度2 + 陀螺仪6
    HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, ACCEL_XOUT_H, 1, buf, 14, 100);
    
    d->Accel_X = (buf[0] << 8) | buf[1];
    d->Accel_Y = (buf[2] << 8) | buf[3];
    d->Accel_Z = (buf[4] << 8) | buf[5];
    // buf[6], buf[7] 是温度，这里跳过
    d->Gyro_X  = (buf[8] << 8) | buf[9];
    d->Gyro_Y  = (buf[10] << 8) | buf[11];
    d->Gyro_Z  = (buf[12] << 8) | buf[13];
}

void MPU6050_Process(){
		mpu_flag = 0;
    MPU6050_Read((MPU6050_Data *)&mpu_data);
		
    // 第0行：加速度 X 轴
    float ax = mpu_data.Accel_X / ACCEL_SENSITIVITY;

    // 第1行：加速度 Y 轴
    float ay = mpu_data.Accel_Y / ACCEL_SENSITIVITY;
		num++;

    // 第2行：加速度 Z 轴
    float az = (mpu_data.Accel_Z) / ACCEL_SENSITIVITY;
		
					
    //灵敏度等于32768/量程
    
    // 第3行：陀螺仪 X 轴（单位 °/s）
    float gx = mpu_data.Gyro_X / GYRO_SENSITIVITY;
    

    // 第4行：陀螺仪 Y 轴
    float gy = mpu_data.Gyro_Y / GYRO_SENSITIVITY;
		
		
    

    // 第5行：陀螺仪 Z 轴
    float gz = mpu_data.Gyro_Z / GYRO_SENSITIVITY;
		
		AngleAcc =atan2(ax,az)/3.14159*180;
		
		
		AngleGyro = Angle + gy *0.05;
		
		float Alpha =0.01;
		Angle = Alpha * AngleAcc + (1 - Alpha ) * AngleGyro;
		
//    if (Angle > 50 || Angle < -50){
//      start_flag=0;
//    }
		PID_Process();
		
		
}