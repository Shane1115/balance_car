#include "main.h"
#include "pid.h"
#include "mpu.h"

/* 参数与控制周�?(10ms)均与江科大标准库已调通版本逐项一�? */
float Actual, Target = -13.0f, Out;
float Ki = 0, Kd = 2.1f, Kp = 6.0f;
float Error0, Error1, ErrorInt;

void PID_Process(void)
{
    Actual = Angle;
    Error0 = Target - Actual;
    /* Ki �? 0 时清零积分，避免调试期间累积出巨大的积分�? */
    if (Ki != 0) { ErrorInt += Error0; } else { ErrorInt = 0; }
    Out = Kp * Error0 + Ki * ErrorInt + Kd * (Error0 - Error1);
    Error1 = Error0;

    if (Out > 100) { Out = 100; }
    if (Out < -100) { Out = -100; }
}