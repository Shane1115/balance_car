#include "main.h"
#include "pid.h"
#include "mpu.h"

float Actual, Target=-12.0f, Out;
float Ki =0 , Kd = 2.1f, Kp = 4.8f;
float Error0, Error1, ErrorInt=0;


void PID_Process(void)
{
		Actual = Angle;
    Error0   = Target - Actual;
    ErrorInt = ErrorInt + Error0;
    Out      = Kp * Error0 + Ki * ErrorInt + Kd * (Error0 - Error1)*2.0f;
    Error1   = Error0;

    if (Out > 100) { Out = 99; }
    if (Out < -100)   { Out = -99;   }
}