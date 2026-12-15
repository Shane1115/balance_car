#ifndef __ENCODER_H
#define __ENCODER_H

#include "main.h"

extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim3;

void  Encoder_Init(void);
void  Encoder_UpdateSpeed(void);

float Encoder_GetSpeedMPS_Left(void);
float Encoder_GetSpeedMPS_Right(void);
float Encoder_GetSpeedRPS_Left(void);
float Encoder_GetSpeedRPS_Right(void);

#endif