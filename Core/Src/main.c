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
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
volatile uint32_t timer_ms = 0; 
MPU6050_Data mpu_data;
volatile uint8_t mpu_flag = 0;
volatile uint8_t oled_flag=0; 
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
Slider_Init(&huart3);
uint8_t byte;
HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
//__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 50);
//__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 50);
char buf[32]; // ���ڴ��Ҫ��ʾ���ַ���
uint32_t last_time = 0;
int16_t Z;
char oled_buf[17];
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1){
		if (HAL_UART_Receive(&huart3, &byte, 1, 1000) == HAL_OK)
        {
            /* ԭ���ط����ֽ� */
            HAL_UART_Transmit(&huart3, &byte, 1, 1000);
				}
//   int l_cm = (int)(Encoder_GetSpeedRPS_Left());  
//        int r_cm = (int)(Encoder_GetSpeedRPS_Right());

//        sprintf(buf, "L:%4d R:%4d", l_cm, r_cm);
//        OLED_ShowString_F8X16(0, 0, (uint8_t *)buf);

//        HAL_Delay(100);         /* 100ms ˢ��һ�Σ�����ˢ����˸ */
		// ��0�У����ٶ� X �ᣨ��λ g��
//				if (mpu_flag) {
//    mpu_flag = 0;
//    MPU6050_Read((MPU6050_Data *)&mpu_data);
//		Z=mpu_data.Accel_Z;
//    // ��0�У����ٶ� X ��
//    float ax = mpu_data.Accel_X / ACCEL_SENSITIVITY;
//    snprintf(oled_buf, sizeof(oled_buf), "AX:%+.2fg", ax);
//    OLED_ShowString_F6X8(0, 0, (uint8_t *)oled_buf);

//    // ��1�У����ٶ� Y ��
//    float ay = mpu_data.Accel_Y / ACCEL_SENSITIVITY;
//    snprintf(oled_buf, sizeof(oled_buf), "AY:%+.2fg", ay);
//    OLED_ShowString_F6X8(1, 0, (uint8_t *)oled_buf);

//    // ��2�У����ٶ� Z ��
//    float az = (mpu_data.Accel_Z-330) / ACCEL_SENSITIVITY;
//		Z=(mpu_data.Accel_Z +Z)/2-2048;
//		snprintf(oled_buf, sizeof(oled_buf), "AZ:%d", Z);
//    OLED_ShowString_F6X8(6, 0, (uint8_t *)oled_buf);
//					
//					//�����ȵ���32768/����
//    snprintf(oled_buf, sizeof(oled_buf), "AZ:%+.2fg", az);
//    OLED_ShowString_F6X8(2, 0, (uint8_t *)oled_buf);

//    // ��3�У������� X �ᣨ��λ ��/s��
//    float gx = mpu_data.Gyro_X / GYRO_SENSITIVITY;
//    snprintf(oled_buf, sizeof(oled_buf), "GX:%+.1fd", gx);
//    OLED_ShowString_F6X8(3, 0, (uint8_t *)oled_buf);

//    // ��4�У������� Y ��
//    float gy = mpu_data.Gyro_Y / GYRO_SENSITIVITY;
//    snprintf(oled_buf, sizeof(oled_buf), "GY:%+.1fd", gy);
//    OLED_ShowString_F6X8(4, 0, (uint8_t *)oled_buf);

//    // ��5�У������� Z ��
//    float gz = mpu_data.Gyro_Z / GYRO_SENSITIVITY;
//    snprintf(oled_buf, sizeof(oled_buf), "GZ:%+.1fd", gz);
//    OLED_ShowString_F6X8(5, 0, (uint8_t *)oled_buf);
//		HAL_Delay(100);
}
        


//		if (time_ms - last_time >= 1000) { // ÿ 1000ms (1��) ����һ����Ļ
//        last_time = time_ms;
//        // ��������ת��Ϊ������ֱ����ʾ������
//        // ����ʹ�� sprintf �� time_ms ��ʽ���� buf ��
//        sprintf(buf, "Time:%u ms", time_ms);
//        // �����û��ṩ�ĺ�����ʾ
//        OLED_ShowString_F8X16(0, 0, (uint8_t *)buf);
//  /* ��ȡ��ǰ������ֵ��ǿתΪ int16_t ��Ϊ���Զ����� 65535 ���ƣ�����ת�� */

    /* USER CODE END WHILE */
    /* USER CODE BEGIN 3 */
  }
    /* USER CODE END WHILE */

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
    if (htim->Instance == TIM4) // ȷ���� TIM4 ������
    {
        timer_ms++; // ÿ��һ���жϣ�1ms������������ 1
				mpu_flag = 1;      
			Encoder_UpdateSpeed();  
    }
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
