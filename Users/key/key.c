#include "key.h"

/*全局变量，用于存储按键键码*/
uint8_t Key_Num;

/**
  * 函    数：按键初始化
  * 说    明：PA2(KEY1)/PA3(KEY2) 已在 CubeMX 中配置为上拉输入（EXTI 上升沿/下降沿触发），
  *           这里不再重复配置，只清键码。按键扫描采用江科大标准库的 20ms 定时采样方式，
  *           由 1ms 的 TIM4 中断调用 Key_Tick()。
  */
void Key_Init(void)
{
	Key_Num = 0;
}

/**
  * 函    数：获取全局变量定义的按键键码
  * 参    数：无
  * 返 回 值：按键键码
  */
uint8_t Key_GetNum(void)
{
	uint8_t Temp;
	if (Key_Num)			//如果全局变量的键码不为0
	{
		/*读取键码并读后清零*/
		Temp = Key_Num;
		Key_Num = 0;
		return Temp;
	}
	return 0;				//没有按键，默认返回0
}

/**
  * 函    数：获取按键状态
  * 参    数：无
  * 返 回 值：有按键按下，直接返回键码（非阻塞），没有按键按下，返回0
  */
uint8_t Key_GetState(void)
{
	if (HAL_GPIO_ReadPin(KEY1_GPIO_Port, KEY1_Pin) == GPIO_PIN_RESET)	//KEY1引脚为0
	{
		return 1;		//直接返回键码1
	}
	if (HAL_GPIO_ReadPin(KEY2_GPIO_Port, KEY2_Pin) == GPIO_PIN_RESET)	//KEY2引脚为0
	{
		return 2;		//直接返回键码2
	}
	return 0;			//没有按键按下，默认返回0
}

/**
  * 函    数：用于驱动按键模块运行的自定义按键定时函数
  * 参    数：无
  * 返 回 值：无
  * 注意事项：此函数必须在主程序中每隔1ms自动执行一次（本工程在 TIM4 回调中调用）
  */
void Key_Tick(void)
{
	/*静态变量默认初值为0，函数退出后保留值和存储空间*/
	static uint8_t Count;					//用于计次分频
	static uint8_t CurrState, PrevState;	//保存按键本次状态和上次状态

	Count ++;			//计次自增
	if (Count >= 20)	//计次20次，即每隔20ms进一次
	{
		Count = 0;		//计次清零，便于下次计次

		/*获取按键的本次状态和上次状态*/
		PrevState = CurrState;			//获取上次状态
		CurrState = Key_GetState();		//获取本次状态

		/*本次键码为0且上次键码不为0，即检测到按键松手瞬间*/
		if (CurrState == 0 && PrevState != 0)
		{
			/*将上次状态的键码复制给全局变量，后续读取此变量即可得知哪个按键按下了*/
			Key_Num = PrevState;
		}
	}
}
