#ifndef BLUE_H
#define BLUE_H

#include "main.h"
#include <stdio.h>
#include <stdarg.h>

/* 接收缓存长度与江科大标准库 BlueSerial_RxPacket[100] 相同 */
#define BLUE_SERIAL_RX_SIZE     100

extern char BlueSerial_RxPacket[BLUE_SERIAL_RX_SIZE];
extern uint8_t BlueSerial_RxFlag;

void BlueSerial_Init(void);
void BlueSerial_SendByte(uint8_t Byte);
void BlueSerial_SendString(char *String);
void BlueSerial_Printf(char *format, ...);

#endif
