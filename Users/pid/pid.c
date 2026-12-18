#include "main.h"
#include "pid.h"

float Actual, Target, Out;
float Ki = 0, Kd = 0, Kp = 0;
float Error0, Error1, ErrorInt;

void PID_Process(void)
{
    Error0   = Target - Actual;
    ErrorInt = ErrorInt + Error0;
    Out      = Kp * Error0 + Ki * ErrorInt + Kd * (Error0 - Error1);
    Error1   = Error0;

    if (Out > 100) { Out = 100; }
    if (Out < 0)   { Out = 0;   }
}