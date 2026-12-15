#include "main.h"
#include "mpu.h"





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