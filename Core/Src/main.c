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
#include "fonts.h"
#include "mpu.h"
#include <stdio.h>
#include "encoder.h"
#include "blue.h"
#include "key.h"
#include "pid.h"
#include "motor.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define OLED_DEBUG_ENABLE 0   /* 0：运行时关闭 OLED 刷新，避免 I2C 阻塞控制；调试时可改为 1 */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
volatile uint32_t timer_ms = 0; 

volatile uint8_t mpu_flag = 0;
volatile uint8_t oled_flag=0; 
volatile uint8_t start_flag=0; 
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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
OLED_Init();
MPU6050_Init();
HAL_TIM_Base_Start_IT(&htim4); 
Encoder_Init();
Slider_Init(&huart3); //？为什么只有滑杆
uint8_t byte;
Key_Init();
HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);

char oled_buf[17];
//__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 50);
//__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 50);


  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1){
			
			Key_Process(&key1, HAL_GPIO_ReadPin(GPIOA, KEY1_Pin));
    Key_Process(&key2, HAL_GPIO_ReadPin(GPIOA, KEY2_Pin));
    
//   int l_cm = (int)(Encoder_GetSpeedRPS_Left());  
//        int r_cm = (int)(Encoder_GetSpeedRPS_Right());

//        sprintf(buf, "L:%4d R:%4d", l_cm, r_cm);
//        OLED_ShowString_F8X16(0, 0, (uint8_t *)buf);

//        HAL_Delay(100);         /* 100ms 刷新一次，防止刷新闪烁 */
		// 第0行：加速度 X 轴（单位 g）
    if (mpu_flag) {
        mpu_flag = 0;
			
        MPU6050_Process();   // 主循环中读取 MPU6050、更新角度并执行 PID

        
    }

#if OLED_DEBUG_ENABLE
    if (oled_flag) {
        oled_flag = 0;
//    snprintf(oled_buf, sizeof(oled_buf), "%+.2fg", ax);
//OLED_ShowString_F8X16(0, 0, (uint8_t *)oled_buf);

snprintf(oled_buf, sizeof(oled_buf), "p %.2f", Kp);
OLED_ShowString_F8X16(0, 0, (uint8_t *)oled_buf);
			
snprintf(oled_buf, sizeof(oled_buf), "i %.2f", Ki);
OLED_ShowString_F8X16(1, 0, (uint8_t *)oled_buf);
			
			snprintf(oled_buf, sizeof(oled_buf), "d %.2f", Kd);
OLED_ShowString_F8X16(2, 0, (uint8_t *)oled_buf);

//snprintf(oled_buf, sizeof(oled_buf), "%+.2fg", az);
//OLED_ShowString_F8X16(2, 0, (uint8_t *)oled_buf);

// 陀螺仪 X 轴（原代码未显示）
// snprintf(oled_buf, sizeof(oled_buf), "%+.1fd", gx);
// OLED_ShowString_F8X16(0, 7, (uint8_t *)oled_buf);

snprintf(oled_buf, sizeof(oled_buf), "A %+.1f", Actual);
OLED_ShowString_F8X16(3, 7, (uint8_t *)oled_buf);

// 陀螺仪 Z 轴（原代码未显示）
// snprintf(oled_buf, sizeof(oled_buf), "%+.1fd", gz);
// OLED_ShowString_F8X16(2, 7, (uint8_t *)oled_buf);
		
		snprintf(oled_buf, sizeof(oled_buf), "%+.1f", Angle);
    OLED_ShowString_F8X16(0, 7, (uint8_t *)oled_buf);
		
		//atan和atan2
		snprintf(oled_buf, sizeof(oled_buf), "T %+.1f", Target);
    OLED_ShowString_F8X16(1, 7, (uint8_t *)oled_buf);
		
		snprintf(oled_buf, sizeof(oled_buf), "O %+.1f", Out);
    OLED_ShowString_F8X16(2, 7, (uint8_t *)oled_buf);
		printf("[plot,%f,%d,%f]",Angle,-RightPWM,AngleGyro);
		
}
#endif


        


		
//  /* 读取当前计数器值。强转为 int16_t 是为了自动处理 65535 回绕（正反转） */

    /* USER CODE END WHILE */
    /* USER CODE BEGIN 3 */
  }
    /* USER CODE END WHILE */
}
    /* USER CODE BEGIN 3 */
  
  /* USER CODE END 3 */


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
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM4) // 确认这是 TIM4 定时器
    {
        timer_ms++; // 每产生一次中断，1ms计数器加1

        Encoder_UpdateSpeed();

        if (timer_ms % 5 == 0) // 每 5ms (200Hz) 置一次标志，在 main 中读取 MPU6050
        {		PID_Process();
						if (Angle > 50.0f || Angle < -50.0f) {
            Motor_Stop();
        } else {
            Motor_Process();
            Motor_SetBoth(-LeftPWM, -RightPWM);
        }
            HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
            mpu_flag = 1;
        }
        if (timer_ms % 200 == 0) // 每 200ms 置一次屏幕刷新标志
        {
            oled_flag = 1;
        }
    }
}

int fputc(int ch, FILE *f)
{
    // 加一个简单的超时计数，防止死等
    uint32_t timeout = 0xFFFF;
    
    // 等待发送数据寄存器空（TXE）
    while (__HAL_UART_GET_FLAG(&huart3, UART_FLAG_TXE) == RESET) {
        if (--timeout == 0) break; // 超时退出，避免卡死
    }
    
    // 直接写数据寄存器
    huart3.Instance->DR = (uint8_t)ch;
    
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
