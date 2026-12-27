#ifndef KEY_H
#define KEY_H

#include "main.h"

#define KEY1_Pin        GPIO_PIN_2
#define KEY1_GPIO_Port  GPIOA
#define KEY2_Pin        GPIO_PIN_3
#define KEY2_GPIO_Port  GPIOA

extern uint8_t Key_Num;

void Key_Init(void);
uint8_t Key_GetNum(void);
uint8_t Key_GetState(void);
void Key_Tick(void);

#endif
