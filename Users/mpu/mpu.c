#include "mpu.h"
#include "i2c.h"

/**
  * 函    数：MPU6050写寄存器
  * 说    明：I2C1 已在 CubeMX 中配置为 400kHz 硬件 I2C（PB6/PB7），
  *           对应标准库 MyI2C 的软件 I2C。
  */
static void MPU6050_WriteReg(uint8_t RegAddress, uint8_t Data)
{
	HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, RegAddress, I2C_MEMADD_SIZE_8BIT,
	                  &Data, 1, 100);
}

/**
  * 函    数：MPU6050初始化
  * 说    明：寄存器值与江科大标准库 MPU6050_Init 完全相同。
  *           标准库版本不做上电陀螺仪零偏校准，零偏直接在中断中按实测值修正。
  */
void MPU6050_Init(void)
{
	MPU6050_WriteReg(PWR_MGMT_1, 0x01);		//取消睡眠模式，选择X轴陀螺仪为时钟源
	HAL_Delay(50);							//等待电源管理寄存器生效
	MPU6050_WriteReg(PWR_MGMT_2, 0x00);		//所有轴均不待机
	MPU6050_WriteReg(SMPLRT_DIV, 0x07);		//采样率分频：1kHz/(1+7)=125Hz
	MPU6050_WriteReg(MPU_CONFIG, 0x00);		//配置DLPF
	MPU6050_WriteReg(GYRO_CONFIG, 0x18);	//陀螺仪满量程 ±2000°/s
	MPU6050_WriteReg(ACCEL_CONFIG, 0x18);	//加速度计满量程 ±16g
	HAL_Delay(100);
}

/**
  * 函    数：MPU6050获取数据
  * 参    数：AccX AccY AccZ 加速度计X、Y、Z轴的数据，范围：-32768~32767
  * 参    数：GyroX GyroY GyroZ 陀螺仪X、Y、Z轴的数据，范围：-32768~32767
  * 返 回 值：无
  * 说    明：从 ACCEL_XOUT_H 开始连续读取14个字节（加速度6 + 温度2 + 陀螺仪6），
  *           与标准库新版 MPU6050_GetData 相同；温度数据不使用。
  */
void MPU6050_GetData(int16_t *AccX, int16_t *AccY, int16_t *AccZ,
                     int16_t *GyroX, int16_t *GyroY, int16_t *GyroZ)
{
	uint8_t Data[14] = {0};

	HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, ACCEL_XOUT_H, I2C_MEMADD_SIZE_8BIT,
	                 Data, 14, 100);

	/*数据拼接，通过输出参数返回*/
	*AccX = (int16_t)((Data[0] << 8) | Data[1]);		//加速度计X轴
	*AccY = (int16_t)((Data[2] << 8) | Data[3]);		//加速度计Y轴
	*AccZ = (int16_t)((Data[4] << 8) | Data[5]);		//加速度计Z轴

													//Data[6]和Data[7]为温度数据，此处不用

	*GyroX = (int16_t)((Data[8] << 8) | Data[9]);		//陀螺仪X轴
	*GyroY = (int16_t)((Data[10] << 8) | Data[11]);	//陀螺仪Y轴
	*GyroZ = (int16_t)((Data[12] << 8) | Data[13]);	//陀螺仪Z轴
}
