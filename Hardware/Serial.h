#ifndef __SERIAL_H
#define __SERIAL_H

#include "stm32f10x.h"

void Serial_Init(void);
void Serial_SendByte(uint8_t Byte);
void Serial_SendString(char *str);
void Serial_SendNum(uint16_t num);
void Serial_SendFloat3(float v);
void Serial_Task(void);

#endif
