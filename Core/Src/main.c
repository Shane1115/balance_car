/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "oled.h"
#include "mpu.h"
#include "encoder.h"
#include "motor.h"
#include "key.h"
#include "blue.h"
#include "pid.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <stdarg.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* 以下控制参数与已测试通过的江科大标准库版本逐项相同 */

/* 机械中值角度：角度环的目标基准（PID_Init 后重新赋给 AnglePID.Target） */
#define MACHINE_MIDDLE      -18.0f
/* 编码器换算：11线编码器4倍频=磁铁一圈44计次，减速比21.3 */
#define ENCODER_PULSE_REV   44.0f
#define GEAR_RATIO          21.3f

/* OLED 运行时显示：
   江科大标准库中 OLED 与 MPU6050 都用软件 I2C，不存在 HAL 的总线锁问题。
   本 HAL 工程中 OLED 和 MPU6050 共用硬件 I2C1，OLED 刷新（主循环、阻塞发送）
   会与 TIM4 中断内的 MPU6050 读取抢同一总线，导致控制采样失败，所以默认关闭。
   只在需要观察参数时临时改为 1；串口波形（[plot,...]）不受影响。 */
#define OLED_DEBUG_ENABLE   0

#define LED_ON()            HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET)
#define LED_OFF()           HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET)
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
int16_t AX, AY, AZ, GX, GY, GZ;		//读取MPU6050的原始数据
uint8_t TimerErrorFlag;				//定时器错误标志位：中断函数执行时间超过1ms时置1
uint16_t TimerCount;				//定时器计数值：可用于计算中断函数执行时间

float AngleAcc;						//由加速度计得到的角度值
float AngleGyro;					//由陀螺仪积分得到的角度值
float Angle;						//互补滤波后的角度值，准确且无漂移

uint8_t KeyNum, RunFlag = 1;		//按键键码，运行标志位

int16_t LeftPWM, RightPWM;			//左PWM，右PWM
int16_t AvePWM, DifPWM;				//平均PWM，差分PWM

float LeftSpeed, RightSpeed;		//左速度，右速度
float AveSpeed, DifSpeed;			//平均速度，差分速度

/* 定义PID结构体变量（参数与已测试通过的江科大标准库完全一致） */
PID_t AnglePID = {					//角度环PID结构体变量
	.Kp = 6,						//比例项权重
	.Ki = 0,						//积分项权重
	.Kd = 3.5*0.6,					//微分项权重

	.OutMax = 100,					//输出限幅的最大值
	.OutMin = -100,					//输出限幅的最小值
};

PID_t SpeedPID = {					//速度环PID结构体变量
	.Kp = -5,						//比例项权重
	.Ki = -0.1,						//积分项权重
	.Kd = 0,						//微分项权重

	.OutMax = 20,					//输出限幅的最大值（作为角度环目标增量）
	.OutMin = -20,					//输出限幅的最小值
};
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
#if OLED_DEBUG_ENABLE
/* 用工程现有的 6x8 字体驱动实现等价于标准库 OLED_Printf(x, y, OLED_6X8, ...) 的输出。
   Page = y / 8（0~7），X = 列（0~127）。 */
static void OLED_Printf6(uint8_t Page, uint8_t X, const char *Format, ...)
{
	char String[32];
	va_list arg;

	va_start(arg, Format);
	vsnprintf(String, sizeof(String), Format, arg);
	va_end(arg);
	OLED_ShowString(Page, X, (uint8_t *)String, TEXTSIZE_F6X8);
}
#endif
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_USART3_UART_Init();

  /* USER CODE BEGIN 2 */
  /* 模块初始化顺序与江科大标准库 main.c 相同 */
  HAL_Delay(1000);
  OLED_Init();					//OLED初始化
  MPU6050_Init();				//MPU6050初始化（寄存器配置与标准库相同）
  BlueSerial_Init();			//蓝牙串口初始化（USART3，38400）
  /* LED_Init()：PC13 已由 MX_GPIO_Init 配置为推挽输出，初始低电平 */
  Key_Init();					//按键初始化
  Motor_Init();					//电机初始化（启动 TIM2 的 PWM 输出）
  Encoder_Init();				//编码器初始化（启动 TIM1/TIM3 编码器接口）
  /* Serial_Init()：与蓝牙共用 USART3，USART3 已由 MX_USART3_UART_Init 初始化 */

  PID_Init(&AnglePID);			//角度环初始化（Target = MACHINE_MIDDLE）
  PID_Init(&SpeedPID);			//速度环初始化（Target = 0，原地直立）
  AnglePID.Target = MACHINE_MIDDLE;
  /* Timer_Init()：TIM4 已由 MX_TIM4_Init 配置为 1ms 更新，这里开启更新中断 */
  HAL_TIM_Base_Start_IT(&htim4);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    /* LED指示程序运行状态 */
    if (RunFlag) { LED_ON(); } else { LED_OFF(); }

    /* 按键控制（与江科大标准库 main.c 一样默认注释掉；Key_Tick 仍在 1ms 中断里运行） */
#if 0
    KeyNum = Key_GetNum();			//获取键码
    if (KeyNum == 1)				//如果K1按下
    {
      if (RunFlag == 0)				//如果RunFlag为0
      {
        PID_Init(&AnglePID);		//启动程序时给PID初始化，清除之前可能遗留的参数
        RunFlag = 1;				//则RunFlag置1
      }
      else							//否则，RunFlag非0
      {
        RunFlag = 0;				//则RunFlag置0
      }
    }
#endif

    /* OLED显示（默认关闭，原因见 OLED_DEBUG_ENABLE 的说明） */
#if OLED_DEBUG_ENABLE
    OLED_CLS();
    OLED_Printf6(0, 0, "  Angle");						//OLED左侧显示角度环参数
    OLED_Printf6(1, 0, "P:%05.2f", AnglePID.Kp);		//角度环Kp
    OLED_Printf6(2, 0, "I:%05.2f", AnglePID.Ki);		//角度环Ki
    OLED_Printf6(3, 0, "D:%05.2f", AnglePID.Kd);		//角度环Kd
    OLED_Printf6(4, 0, "T:%+05.1f", AnglePID.Target);	//角度环目标值
    OLED_Printf6(5, 0, "A:%+05.1f", Angle);			//角度环实际值
    OLED_Printf6(6, 0, "O:%+05.0f", AnglePID.Out);		//角度环输出值
    OLED_Printf6(7, 0, "GY:%+05d", GY);				//显示GY，便于校准陀螺仪零漂
    OLED_Printf6(0, 50, "Speed");						//OLED中间显示速度环参数
    OLED_Printf6(1, 50, "%05.2f", SpeedPID.Kp);		//速度环Kp
    OLED_Printf6(2, 50, "%05.2f", SpeedPID.Ki);		//速度环Ki
    OLED_Printf6(3, 50, "%05.2f", SpeedPID.Kd);		//速度环Kd
    OLED_Printf6(4, 50, "%+05.1f", SpeedPID.Target);	//速度环目标值
    OLED_Printf6(5, 50, "%+05.1f", AveSpeed);			//速度环实际值
    OLED_Printf6(6, 50, "%+05.0f", SpeedPID.Out);		//速度环输出值
#endif

    /* 蓝牙串口接收数据包处理                                           */
    /* 规定的数据包格式为：[数据1,数据2,数据3,...]                       */
    if (BlueSerial_RxFlag == 1)		//如果收到数据包
    {
      char *Tag = strtok(BlueSerial_RxPacket, ",");	//提取数据1，定义为标签Tag
      if (Tag != NULL)
      {
        if (strcmp(Tag, "key") == 0)					//Tag为key，收到按键数据包
        {
          /* 此处可执行按键操作，参考代码中暂时没用到 */
        }
        else if (strcmp(Tag, "slider") == 0)			//Tag为slider，收到滑杆数据包
        {
          char *Name = strtok(NULL, ",");				//提取数据2，定义为滑杆名称
          char *Value = strtok(NULL, ",");				//提取数据3，定义为滑杆值

          /* 执行滑杆操作（缩放系数与参考代码一致） */
          if (Name != NULL && Value != NULL)
          {
            if (strcmp(Name, "AngleKp") == 0)			//如果滑杆名称是AngleKp
            {
              AnglePID.Kp = atof(Value);				//把滑杆值赋值给角度环Kp
            }
            else if (strcmp(Name, "AngleKi") == 0)
            {
              AnglePID.Ki = atof(Value);
            }
            else if (strcmp(Name, "AngleKd") == 0)
            {
              AnglePID.Kd = atof(Value);
            }
            else if (strcmp(Name, "SpeedKp") == 0)		//如果滑杆名称是SpeedKp
            {
              SpeedPID.Kp = -atof(Value) / 100.0;		//把滑杆值赋值给速度环Kp
            }
            else if (strcmp(Name, "SpeedKi") == 0)
            {
              SpeedPID.Ki = -atof(Value) / 100.0;
            }
            else if (strcmp(Name, "SpeedKd") == 0)
            {
              SpeedPID.Kd = -atof(Value) / 100.0;
            }
          }
        }
        else if (strcmp(Tag, "joystick") == 0)			//Tag为joystick，收到摇杆数据包
        {
          char *pLH = strtok(NULL, ",");				//提取数据2
          char *pLV = strtok(NULL, ",");				//提取数据3
          char *pRH = strtok(NULL, ",");				//提取数据4
          char *pRV = strtok(NULL, ",");				//提取数据5
          if (pLH != NULL && pLV != NULL && pRH != NULL && pRV != NULL)
          {
            int8_t LH = (int8_t)atoi(pLH);				//摇杆值LH
            int8_t LV = (int8_t)atoi(pLV);				//摇杆值LV
            int8_t RH = (int8_t)atoi(pRH);				//摇杆值RH
            int8_t RV = (int8_t)atoi(pRV);				//摇杆值RV
            (void)LH;
            (void)RV;

            /* 执行摇杆操作 */
            SpeedPID.Target = LV / 25.0;				//前后行进控制速度环目标值
            DifPWM = RH / 2;							//左右转弯控制差分PWM
          }
        }
      }

      BlueSerial_RxFlag = 0;				//处理完成后，标志位置0，允许接收下一个数据包
    }

    /* 蓝牙串口打印波形，需配合蓝牙串口小程序实现波形绘制 */
    BlueSerial_Printf("[plot,%f,%f]", SpeedPID.Target, AveSpeed);
    /* USER CODE END 3 */
  }
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
/**
  * @brief  TIM4 更新中断回调：每 1ms 进入一次
  *         原江科大标准库中这段代码位于 TIM4_IRQHandler 内；
  *         HAL 库由 HAL_TIM_IRQHandler 清除更新标志后调用本回调，逻辑逐行对应。
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
	static uint16_t Count0, Count1;

	if (htim->Instance == TIM4)
	{
		/* 进入中断后，立刻清标志位：HAL_TIM_IRQHandler 已在调用本回调前清除 UIF */
		/* 如果退出前标志位又置1了，说明中断函数执行时间超过了定时时间（1ms） */

		Key_Tick();				//调用按键的Tick函数

		/* 计次分频 */
		Count0 ++;				//计次自增
		if (Count0 >= 10)		//如果计次10次，即每隔10ms进一次
		{
			Count0 = 0;			//计次清零，便于下次计次

			/* 在中断里读取MPU6050，可以保证读取间隔为10ms */
			MPU6050_GetData(&AX, &AY, &AZ, &GX, &GY, &GZ);

			/* 校准陀螺仪Y轴零漂 */
			GY -= 16;

			if (GY == -17)
			{
				GY = 0;
			}

			/* 由加速度计计算得到角度值：atan2得到弧度，/3.14159*180转为角度 */
			AngleAcc = -atan2(AX, AZ) / 3.14159 * 180;

			/* 校准中心角度 */
			AngleAcc += 0.5;

			/* 由陀螺仪积分得到角度值：32768对应满量程，2000为°/s，0.01为10ms */
			AngleGyro = Angle + GY / 32768.0 * 2000 * 0.01;

			/* 执行互补滤波 */
			float Alpha = 0.01;		//互补滤波系数
			Angle = Alpha * AngleAcc + (1 - Alpha) * AngleGyro;

			/* 平衡车倒地后自动停止PID程序 */
			if (Angle > 50 || Angle < -50)	//角度超过-50度~50度的范围，认为平衡车倒地了
			{
				RunFlag = 0;
			}

			/* 执行PID调控程序 */
			if (RunFlag)					//RunFlag非0时，启动PID程序
			{
				/* 角度环PID控制 */
				AnglePID.Actual = Angle;	//角度环实际值为Angle
				PID_Update(&AnglePID);		//一步完成PID计算和更新
				AvePWM = -AnglePID.Out;		//角度环输出取反后给到电机平均PWM

				/* 控制量转换 */
				LeftPWM = AvePWM + DifPWM / 2;		//平均PWM和差分PWM得到左轮PWM
				RightPWM = AvePWM - DifPWM / 2;		//平均PWM和差分PWM得到右轮PWM

				/* PWM限幅：上式计算后可能超出电机允许的PWM范围，限制在-100~100内 */
				if (LeftPWM > 100) {LeftPWM = 100;} else if (LeftPWM < -100) {LeftPWM = -100;}
				if (RightPWM > 100) {RightPWM = 100;} else if (RightPWM < -100) {RightPWM = -100;}

				/* PWM输出给电机 */
				Motor_SetPWM(1, -LeftPWM);		//LeftPWM输出给左轮电机
				Motor_SetPWM(2, -RightPWM);		//RightPWM输出给右轮电机
			}
			else		//RunFlag为0时，停止PID程序
			{
				/* 左右电机PWM均设置为0 */
				Motor_SetPWM(1, 0);
				Motor_SetPWM(2, 0);
			}
		}

		/* 计次分频：每50ms进一次，执行速度环 */
		Count1 ++;				//计次自增
		if (Count1 >= 50)		//如果计次50次，即每隔50ms进一次
		{
			Count1 = 0;			//计次清零，便于下次计次

			/* 编码器磁铁旋转一圈，计次增量为44（11线×4倍频），读取间隔50ms（0.05s） */
			/* 磁铁旋转速度 = 计次增量 / 44 / 0.05（转每秒）；再除以减速比得到车轮转速 */
			LeftSpeed = Encoder_Get(1) / ENCODER_PULSE_REV / 0.05 / GEAR_RATIO;
			RightSpeed = Encoder_Get(2) / ENCODER_PULSE_REV / 0.05 / GEAR_RATIO;

			/* 信号量转换 */
			AveSpeed = (LeftSpeed + RightSpeed) / 2.0;	//由左轮速度和右轮速度计算平均速度
			DifSpeed = LeftSpeed - RightSpeed;			//由左轮速度和右轮速度计算差分速度

			/* 执行PID调控程序 */
			if (RunFlag)					//RunFlag非0时，启动PID程序
			{
				/* 速度环PID控制 */
				SpeedPID.Actual = AveSpeed;		//速度环实际值为AveSpeed
				PID_Update(&SpeedPID);			//一步完成PID计算和更新
				AnglePID.Target = MACHINE_MIDDLE + SpeedPID.Out;	//机械中值叠加速度环输出，构成串级PID
			}
		}

		/* 中断函数退出前，再次检查标志位 */
		if (__HAL_TIM_GET_FLAG(htim, TIM_FLAG_UPDATE) != RESET)
		{
			/* 标志位又置1了，说明中断函数执行时间超过了定时时间（1ms） */
			TimerErrorFlag = 1;

			/* 清标志位，避免中断连续触发，导致主函数完全无法执行 */
			__HAL_TIM_CLEAR_FLAG(htim, TIM_FLAG_UPDATE);
		}

		/* 中断函数退出前，读取计数器的值，此值可用于测量中断函数的具体执行时间 */
		TimerCount = (uint16_t)__HAL_TIM_GET_COUNTER(htim);
	}
}

/* printf 重定向到 USART3（与江科大标准库 Serial.c 的 fputc 相同） */
int fputc(int ch, FILE *f)
{
	BlueSerial_SendByte((uint8_t)ch);
	return ch;
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
