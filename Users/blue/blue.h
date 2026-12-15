#ifndef SLIDER_PARSER_H
#define SLIDER_PARSER_H  //如果没有定义就定义，防止重复

#include "main.h"
#include <string.h>
#include <stdlib.h>
#include <stdio.h>

#define RX_FRAME_MAX   64U      /* 单帧最大长度 */

typedef struct {
    char name[32];              /* 滑杆名称 */
    int  value;                 /* 参数值   */
} SliderData_t;

/* 初始化接收（在 main 中调用一次） */
void Slider_Init(UART_HandleTypeDef *huart);

/* 解析一帧字符串，成功返回 1 */
uint8_t Slider_Parse(const char *frame, SliderData_t *out);

#endif