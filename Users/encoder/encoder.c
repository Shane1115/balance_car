#include "encoder.h"

/* ============ 按实际硬件修改 ============ */
#define ENCODER_PPR        13.0f      /* 编码器线数 */
#define GEAR_RATIO         30.0f      /* 减速比 */
#define WHEEL_RADIUS_M     0.0325f    /* 轮半径，m（直径65mm） */

#define ENCODER_CPR        (ENCODER_PPR * 4.0f * GEAR_RATIO)  /* 4倍频，轮转一圈总计数 */

#define SPEED_CALC_MS      20U        /* 每10ms计算一次速度 */
/* ======================================== */

/* 16 位计数器缓存 */
static int16_t current_cnt_left  = 0, last_cnt_left  = 0;
static int16_t current_cnt_right = 0, last_cnt_right = 0;

/* 10ms 内的累积增量 */
static int32_t sum_cnt_left  = 0;
static int32_t sum_cnt_right = 0;
static uint16_t tick_cnt = 0;

/* 速度结果 */
static volatile float speed_rpm_left  = 0.0f, speed_rpm_right = 0.0f;
static volatile float speed_mps_left  = 0.0f, speed_mps_right = 0.0f;

void Encoder_Init(void)
{
    HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);

    __HAL_TIM_SET_COUNTER(&htim1, 0);
    __HAL_TIM_SET_COUNTER(&htim3, 0);

    current_cnt_left  = 0;  last_cnt_left  = 0;
    current_cnt_right = 0;  last_cnt_right = 0;
    sum_cnt_left  = 0;      sum_cnt_right  = 0;
    tick_cnt = 0;

    speed_rpm_left = speed_rpm_right = 0.0f;
    speed_mps_left = speed_mps_right = 0.0f;
}

/* ============================================================
 *  在 TIM4 1ms 中断回调里调用
 * ============================================================ */
void Encoder_UpdateSpeed(void)
{
    int16_t diff;

    /* ---- 左轮（TIM1） ---- */
    current_cnt_left  = (int16_t)__HAL_TIM_GET_COUNTER(&htim1);
    /* 无符号相减再转有符号，天然处理 16 位回绕 */
    diff = (int16_t)((uint16_t)current_cnt_left - (uint16_t)last_cnt_left);
    last_cnt_left = current_cnt_left;
    sum_cnt_left += diff;

    /* ---- 右轮（TIM3） ---- */
    current_cnt_right = (int16_t)__HAL_TIM_GET_COUNTER(&htim3);
    diff = (int16_t)((uint16_t)current_cnt_right - (uint16_t)last_cnt_right);
    last_cnt_right = current_cnt_right;
    sum_cnt_right += diff;

    /* ---- 每 SPEED_CALC_MS 算一次速度 ---- */
    tick_cnt++;
    if (tick_cnt >= SPEED_CALC_MS)
    {
        tick_cnt = 0;

        const float T = (float)SPEED_CALC_MS / 1000.0f;   /* 计算周期，秒 */

        /* RPM = (脉冲数 / 每转计数) / T * 60 */
        speed_rpm_left  = ((float)sum_cnt_left  / ENCODER_CPR) * (60.0f / T);
        speed_rpm_right = ((float)sum_cnt_right / ENCODER_CPR) * (60.0f / T);

        /* m/s = RPM / 60 * 2πR */
        speed_mps_left  = speed_rpm_left  * 2.0f * 3.1415926f * WHEEL_RADIUS_M / 60.0f;
        speed_mps_right = speed_rpm_right * 2.0f * 3.1415926f * WHEEL_RADIUS_M / 60.0f;

        /* 清空累积，进入下一个 10ms 周期 */
        sum_cnt_left  = 0;
        sum_cnt_right = 0;
    }
}

float Encoder_GetSpeedMPS_Left(void)  { return speed_mps_left;  }
float Encoder_GetSpeedMPS_Right(void) { return speed_mps_right; }
float Encoder_GetSpeedRPM_Left(void)  { return speed_rpm_left;  }
float Encoder_GetSpeedRPM_Right(void) { return speed_rpm_right; }