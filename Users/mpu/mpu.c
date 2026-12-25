#include "main.h"
#include "mpu.h"
#include "oled.h"
#include <stdio.h>
#include <math.h>
#include "pid.h"
#include "key.h"
#include "motor.h"

MPU6050_Data mpu_data;
float AngleAcc;
float AngleGyro;
float Angle = 0;


/* 静止校准时得到的陀螺仪零偏，单位 °/s */
float GyroOffset_X = 0.0f;
float GyroOffset_Y = 0.0f;
float GyroOffset_Z = 0.0f;

#define GYRO_CALIB_SAMPLES 500
/* 互补滤波时间常数（秒）：越小响应越快，但加速度计噪声影响越大 */
#define ANGLE_FILTER_TAU 0.99f

// 最简初始化：唤醒 + 设置量程
void MPU6050_Init(void) {
    uint8_t data;

    // 1. 唤醒设备，并选择 X 轴陀螺仪 PLL 作为时钟源
    data = 0x01;
    HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, PWR_MGMT_1, 1, &data, 1, 100);
    HAL_Delay(50);

    // 2. 低通滤波 DLPF：加速度 94Hz，陀螺仪 98Hz（内部陀螺仪输出 1kHz）
    data = 0x02;
    HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, MPU_CONFIG, 1, &data, 1, 100);

    // 3. 设置采样率分频（1kHz/(1+4)=200Hz）
    data = 0x04;
    HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, SMPLRT_DIV, 1, &data, 1, 100);

    // 4. 加速度量程 ±4g (灵敏度 8192 LSB/g)
    data = 0x08;
    HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, ACCEL_CONFIG, 1, &data, 1, 100);

    // 5. 陀螺仪量程 ±500°/s (灵敏度 65.5 LSB/(°/s))
    data = 0x08;
    HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, GYRO_CONFIG, 1, &data, 1, 100);

    HAL_Delay(100);

    // 6. 静止校准陀螺仪零偏，上电后约 1 秒内不要移动模块
    MPU6050_CalibrateGyro();
}

// 读取原始数据（一次性连续读取14字节，效率最高）
void MPU6050_Read(MPU6050_Data *d) {
    uint8_t buf[14];
    // 从 0x3B 开始连续读 14 字节：加速度6 + 温度2 + 陀螺仪6
    HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, ACCEL_XOUT_H, 1, buf, 14, 100);

    d->Accel_X = (int16_t)((buf[0] << 8) | buf[1]);
    d->Accel_Y = (int16_t)((buf[2] << 8) | buf[3]);
    d->Accel_Z = (int16_t)((buf[4] << 8) | buf[5]);
    // buf[6], buf[7] 是温度，这里跳过
    d->Gyro_X  = (int16_t)((buf[8] << 8) | buf[9]);
    d->Gyro_Y  = (int16_t)((buf[10] << 8) | buf[11]);
    d->Gyro_Z  = (int16_t)((buf[12] << 8) | buf[13]);
}

/* 静止校准：多次采样陀螺仪原始值求平均，得到零偏（°/s） */
void MPU6050_CalibrateGyro(void) {
    MPU6050_Data d;
    int32_t sum_x = 0, sum_y = 0, sum_z = 0;
    int i;

    for (i = 0; i < GYRO_CALIB_SAMPLES; i++) {
        MPU6050_Read(&d);
        sum_x += d.Gyro_X;
        sum_y += d.Gyro_Y;
        sum_z += d.Gyro_Z;
        HAL_Delay(2);
    }
    //这里先求和，下面再除以求和次数

    GyroOffset_X = (float)sum_x / GYRO_CALIB_SAMPLES / GYRO_SENSITIVITY;
    GyroOffset_Y = (float)sum_y / GYRO_CALIB_SAMPLES / GYRO_SENSITIVITY;
    GyroOffset_Z = (float)sum_z / GYRO_CALIB_SAMPLES / GYRO_SENSITIVITY;
}

void MPU6050_Process(void) {
    static uint32_t last_ms = 0;
    uint32_t now;
    float dt;
    float ax, ay, az;
    float gx, gy, gz;
    float alpha;

    MPU6050_Read(&mpu_data);

    // 第0行：加速度 X 轴
    ax = mpu_data.Accel_X / ACCEL_SENSITIVITY ;

    // 第1行：加速度 Y 轴
    ay = mpu_data.Accel_Y / ACCEL_SENSITIVITY;
    

    // 第2行：加速度 Z 轴
    az = mpu_data.Accel_Z / ACCEL_SENSITIVITY;

    //灵敏度等于32768/量程
    // 第3行：陀螺仪 X 轴（单位 °/s），减去静止零偏
    gx = (float)mpu_data.Gyro_X / GYRO_SENSITIVITY - GyroOffset_X;

    // 第4行：陀螺仪 Y 轴
    gy = (float)mpu_data.Gyro_Y / GYRO_SENSITIVITY - GyroOffset_Y;

    // 第5行：陀螺仪 Z 轴
    gz = (float)mpu_data.Gyro_Z / GYRO_SENSITIVITY - GyroOffset_Z;

    // 用真实时间间隔积分，不再写死 0.05s
    now = timer_ms;
    dt = (float)(now - last_ms) / 1000.0f;
    last_ms = now;
    if (dt <= 0.0f || dt > 0.2f) {
        dt = 0.005f;   // 首次调用或异常时按 5ms (200Hz) 处理
    }

    AngleAcc = - atan2f(ax, az) / 3.14159265f * 180.0f +0.5f;

    AngleGyro = Angle + gy * dt;

    // 一阶互补滤波：时间常数 0.05s
    alpha = dt / (ANGLE_FILTER_TAU + dt);
    Angle = alpha * AngleAcc + (1.0f - alpha) * AngleGyro;
		
    

    (void)ay;
    (void)gx;
    (void)gz;

    //把变量强制转换为 void 类型，意思是"我声明了这个变量，但故意不用它"
}
