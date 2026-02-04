#ifndef __TIMER_H
#define __TIMER_H

#include "stm32f10x.h"

void Timer_Init(void);
uint8_t Timer_GetFlag_1ms(void);
void Timer_Task_1ms(void);
uint8_t Timer_GetFlag_Sample(void);

/* 新增：采样周期接口（ms） */
void Timer_SetSamplePeriod(uint16_t period_ms);
uint16_t Timer_GetSamplePeriod(void);

#endif
