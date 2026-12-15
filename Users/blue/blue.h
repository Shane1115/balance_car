#ifndef BLUE_H
#define BLUE_H

#include "main.h"
#include <string.h>
#include <stdlib.h>
#include <stdio.h>

#define RX_FRAME_MAX   64U      /* 单帧最大长度 */
#define KEY_NAME_MAX   32U      /* 按键名最大长度 */

/* 滑杆：[slider,名称,数值] */
typedef struct {
    char name[32];              /* 滑杆名称 */
    int  value;                 /* 参数值   */
} SliderData_t;

/* 按键状态 */
typedef enum {
    KEY_STATE_UP   = 0,         /* 松开 */
    KEY_STATE_DOWN = 1          /* 按下 */
} KeyState_t;

/* 按键：[key,按键名,up/down] */
typedef struct {
    char    name[KEY_NAME_MAX]; /* 按键名 */
    uint8_t state;              /* KeyState_t 枚举值 */
} KeyData_t;

/* 摇杆：[joystick,左X,左Y,右X,右Y] */
typedef struct {
    int lx;                     /* 左摇杆 X 轴 */
    int ly;                     /* 左摇杆 Y 轴 */
    int rx;                     /* 右摇杆 X 轴 */
    int ry;                     /* 右摇杆 Y 轴 */
} JoystickData_t;

/* 初始化接收（在 main 中调用一次） */
void Slider_Init(UART_HandleTypeDef *huart);

/* 解析一帧字符串，成功返回 1 */
uint8_t Slider_Parse(const char *frame, SliderData_t *out);
uint8_t Key_Parse(const char *frame, KeyData_t *out);
uint8_t Joystick_Parse(const char *frame, JoystickData_t *out);

/* 最近一次解析成功的数据（在串口中断中更新，主循环可直接读取） */
extern volatile KeyData_t      g_key;
extern volatile JoystickData_t g_joystick;

#endif
