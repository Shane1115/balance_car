#include "motor.h"
#include "tim.h"
#include "pid.h"

int16_t LeftPWM,RightPWM;
int16_t AvePWM , DifPWM;

#include "motor.h"

/* 右轮：TIM2_CH1，方向脚 PA4/PA5 */
void Motor_Right_Set(int16_t speed)
{
    uint32_t out;

    if (speed > MOTOR_SPEED_MAX)
    {
        speed = MOTOR_SPEED_MAX;
    }
    else if (speed < MOTOR_SPEED_MIN)
    {
        speed = MOTOR_SPEED_MIN;
    }

    if (speed > 0)
    {
        /* 右轮正转：PA4=SET, PA5=RESET */
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);
        out = (uint32_t)speed;
    }
    else if (speed < 0)
    {
        /* 右轮反转：PA4=RESET, PA5=SET */
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);
        out = (uint32_t)(-speed);
    }
    else
    {
        /* 停止：方向脚复位，PWM=0 */
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);
        out = 0;
    }

    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, out);
}

/* 左轮：TIM2_CH2，方向脚 PB0/PB1 */
void Motor_Left_Set(int16_t speed)
{
    uint32_t out;

    if (speed > MOTOR_SPEED_MAX)
    {
        speed = MOTOR_SPEED_MAX;
    }
    else if (speed < MOTOR_SPEED_MIN)
    {
        speed = MOTOR_SPEED_MIN;
    }

    if (speed > 0)
    {
        /* 左轮正转：PB0=SET, PB1=RESET */
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);
        out = (uint32_t)speed;
    }
    else if (speed < 0)
    {
        /* 左轮反转：PB0=RESET, PB1=SET */
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_SET);
        out = (uint32_t)(-speed);
    }
    else
    {
        /* 停止：方向脚复位，PWM=0 */
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);
        out = 0;
    }

    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, out);
}

/* 左右轮同时设置 */
void Motor_SetBoth(int16_t left_speed, int16_t right_speed)
{
    Motor_Left_Set(left_speed);
    Motor_Right_Set(right_speed);
}

/* 停止：PWM 置 0，方向脚全部 RESET */
void Motor_Stop(void)
{
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 0);

    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);
}

void Motor_Process(void){
	AvePWM = Out;
	
	LeftPWM = AvePWM + DifPWM / 2;
	RightPWM = AvePWM - DifPWM / 2;
}