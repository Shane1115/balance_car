#include "encoder.h"
#include "tim.h"

/**
  * 函    数：编码器初始化
  * 说    明：TIM1（PA8/PA9，左电机）与 TIM3（PA6/PA7，右电机）的编码器模式、
  *           ARR/PSC、输入滤波等由 CubeMX 生成的 MX_TIM1_Init / MX_TIM3_Init 配置
  *           （滤波参数与江科大标准库一致：TIM1 5/5，TIM3 10/0）。
  *           这里只负责启动编码器接口并清零计数器，对应标准库 TIM_Cmd(TIMx, ENABLE)。
  */
void Encoder_Init(void)
{
	HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL);
	HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);

	__HAL_TIM_SET_COUNTER(&htim1, 0);
	__HAL_TIM_SET_COUNTER(&htim3, 0);
}

/**
  * 函    数：获取编码器的增量值
  * 参    数：n 指定左电机还是右电机，范围：1（左电机），2（右电机）
  * 返 回 值：自上此调用此函数后，编码器的增量值
  * 说    明：与江科大标准库 Encoder_Get 相同，读完计数器后将其清零。
  */
int16_t Encoder_Get(uint8_t n)
{
	int16_t Temp;
	if (n == 1)					//指定左电机
	{
		Temp = (int16_t)__HAL_TIM_GET_COUNTER(&htim1);
		__HAL_TIM_SET_COUNTER(&htim1, 0);
		return Temp;			//返回TIM1（左电机编码器）CNT增量值
	}
	else if (n == 2)			//指定右电机
	{
		Temp = (int16_t)__HAL_TIM_GET_COUNTER(&htim3);
		__HAL_TIM_SET_COUNTER(&htim3, 0);
		return Temp;			//返回TIM3（右电机编码器）CNT增量值
	}
	return 0;		//参数n非法，默认返回0
}
