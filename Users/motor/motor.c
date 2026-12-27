#include "motor.h"
#include "tim.h"

/**
  * 函    数：直流电机初始化
  * 说    明：方向脚 PA4/PA5（右）、PB0/PB1（左）以及 TIM2 PWM 通道
  *           已由 MX_GPIO_Init / MX_TIM2_Init 配置（ARR=100-1，PSC=72-1，10kHz）。
  *           这里启动 PWM 输出，对应标准库 PWM_Init 中的 TIM_Cmd(TIM2, ENABLE)。
  */
void Motor_Init(void)
{
	HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
}

/**
  * 函    数：直流电机设置PWM
  * 参    数：n 指定左电机还是右电机，范围：1（左电机），2（右电机）
  * 参    数：PWM 要设置的PWM值，范围：-100~100（负数为反转）
  * 返 回 值：无
  * 说    明：方向脚与 PWM 通道的对应关系、正负方向与江科大标准库 Motor_SetPWM 相同。
  */
void Motor_SetPWM(uint8_t n, int8_t PWM)
{
	if (n == 1)			//指定左电机（TIM2_CH2/PA1，方向脚PB0/PB1）
	{
		if (PWM >= 0)							//如果设置正转的PWM
		{
			HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);	//PB0置高电平
			HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);	//PB1置低电平
			__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, (uint16_t)PWM);
		}
		else									//否则，即设置反转的PWM
		{
			HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);	//PB0置低电平
			HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_SET);	//PB1置高电平
			__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, (uint16_t)(-PWM));
		}
	}
	else if (n == 2)	//指定右电机（TIM2_CH1/PA0，方向脚PA4/PA5）
	{
		if (PWM >= 0)							//如果设置正转的PWM
		{
			HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);	//PA4置高电平
			HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);	//PA5置低电平
			__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, (uint16_t)PWM);
		}
		else									//否则，即设置反转的PWM
		{
			HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);	//PA4置低电平
			HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);	//PA5置高电平
			__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, (uint16_t)(-PWM));
		}
	}
}
