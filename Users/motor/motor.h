#ifndef __MOTOR_H
#define __MOTOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"   /* 包含 htim2、GPIO 定义等，按你工程实际头文件调整 */

/* 速度范围：-100 ~ 100
 * >0 正转，<0 反转，0 停止
 * 绝对值即 PWM 比较值（TIM2 ARR = 100）
 */
#define MOTOR_SPEED_MIN     (-100)
#define MOTOR_SPEED_MAX     (100)

extern	int16_t LeftPWM,RightPWM;
extern int16_t AvePWM , DifPWM;
/* 右轮：TIM2_CH1，方向脚 PA4/PA5 */
void Motor_Right_Set(int16_t speed);

/* 左轮：TIM2_CH2，方向脚 PB0/PB1 */
void Motor_Left_Set(int16_t speed);

/* 左右轮同时设置 */
void Motor_SetBoth(int16_t left_speed, int16_t right_speed);

/* 停止：PWM 置 0，方向脚全部 RESET */
void Motor_Stop(void);
void Motor_Process(void);

#ifdef __cplusplus
}
#endif

#endif /* __MOTOR_H */

