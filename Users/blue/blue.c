#include "blue.h"
#include "usart.h"

/* 与江科大标准库 BlueSerial.c 相同的全局变量和数据包格式：
   BlueSerial_RxPacket 保存 [ ] 之间的内容（不含中括号），收到完整一帧后 BlueSerial_RxFlag=1 */
char BlueSerial_RxPacket[BLUE_SERIAL_RX_SIZE];
uint8_t BlueSerial_RxFlag;

static uint8_t BlueSerial_RxState = 0;		//接收状态机：0=等待包头，1=接收数据
static uint8_t BlueSerial_pRxPacket = 0;	//当前接收位置
static uint8_t BlueSerial_RxByte;			//单字节接收缓冲

/**
  * 函    数：蓝牙串口初始化
  * 说    明：USART3（PB10/PB11，38400 8N1）已由 CubeMX 的 MX_USART3_UART_Init 初始化，
  *           这里启动 HAL 的单字节中断接收。接收状态机与标准库 BlueSerial 相同。
  */
void BlueSerial_Init(void)
{
	BlueSerial_RxState = 0;
	BlueSerial_pRxPacket = 0;
	BlueSerial_RxFlag = 0;
	HAL_UART_Receive_IT(&huart3, &BlueSerial_RxByte, 1);
}

/**
  * 函    数：蓝牙串口发送一个字节
  * 参    数：Byte 要发送的一个字节
  * 返 回 值：无
  */
void BlueSerial_SendByte(uint8_t Byte)
{
	while (__HAL_UART_GET_FLAG(&huart3, UART_FLAG_TXE) == RESET);	//等待发送寄存器空
	huart3.Instance->DR = Byte;		//写入数据寄存器后USART自动发送
}

/**
  * 函    数：蓝牙串口发送一个字符串
  * 参    数：String 要发送字符串的首地址
  * 返 回 值：无
  */
void BlueSerial_SendString(char *String)
{
	uint16_t i;
	for (i = 0; String[i] != '\0'; i ++)	//遍历字符数组，遇到字符串结束标志后停止
	{
		BlueSerial_SendByte((uint8_t)String[i]);
	}
}

/**
  * 函    数：格式化并发送字符串
  * 参    数：format 格式化字符串
  * 参    数：... 可变的参数列表
  * 返 回 值：无
  */
void BlueSerial_Printf(char *format, ...)
{
	char String[100];				//与标准库相同的100字节格式化缓冲
	va_list arg;

	va_start(arg, format);
	vsnprintf(String, sizeof(String), format, arg);
	va_end(arg);
	BlueSerial_SendString(String);
}

/**
  * 函    数：USART3 接收完成回调（HAL 中相当于标准库的 USART3_IRQHandler）
  * 说    明：状态机逻辑与标准库 BlueSerial.c 的 USART3_IRQHandler 相同；
  *           另外增加了缓存溢出保护，防止超长帧越界。
  */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
	if (huart->Instance == USART3)
	{
		uint8_t RxData = BlueSerial_RxByte;	//读取本次接收到的数据

		if (BlueSerial_RxState == 0)		//状态0：接收数据包包头
		{
			if (RxData == '[' && BlueSerial_RxFlag == 0)	//是包头且上一包已处理完毕
			{
				BlueSerial_RxState = 1;		//置下一个状态
				BlueSerial_pRxPacket = 0;	//数据包的位置归零
			}
		}
		else if (BlueSerial_RxState == 1)	//状态1：接收数据，同时判断包尾
		{
			if (RxData == ']')				//如果收到包尾
			{
				BlueSerial_RxState = 0;
				BlueSerial_RxPacket[BlueSerial_pRxPacket] = '\0';	//添加字符串结束标志
				BlueSerial_RxFlag = 1;		//成功接收一个数据包
			}
			else if (BlueSerial_pRxPacket < BLUE_SERIAL_RX_SIZE - 1)
			{
				BlueSerial_RxPacket[BlueSerial_pRxPacket] = (char)RxData;
				BlueSerial_pRxPacket ++;
			}
			else							//溢出：丢弃本帧，等待下一个 '['
			{
				BlueSerial_RxState = 0;
				BlueSerial_pRxPacket = 0;
			}
		}

		/* 重新开启接收，形成连续中断接收 */
		HAL_UART_Receive_IT(huart, &BlueSerial_RxByte, 1);
	}
}

/**
  * 函    数：USART3 错误回调
  * 说    明：发生上溢/帧错误时 HAL 会停止接收，这里清除错误并重新开启接收，
  *           避免蓝牙数据中断后无法恢复。
  */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
	if (huart->Instance == USART3)
	{
		__HAL_UART_CLEAR_PEFLAG(huart);
		HAL_UART_Receive_IT(huart, &BlueSerial_RxByte, 1);
	}
}
