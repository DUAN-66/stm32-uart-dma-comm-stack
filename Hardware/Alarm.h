#ifndef __ALARM_H
#define __ALARM_H

#include "stm32f10x.h"

typedef enum
{
    SYS_NORMAL = 0,
    SYS_ALARM  = 1,
} SysState_t;

void Alarm_Init(void);

/* 阈值/滞回（mV） */
void Alarm_SetThreshold_mV(uint16_t th_mV);
void Alarm_SetHys_mV(uint16_t hys_mV);
uint16_t Alarm_GetThreshold_mV(void);
uint16_t Alarm_GetHys_mV(void);

SysState_t Alarm_GetState(void);
void Alarm_Ack(void);

/* 1ms 调用：报警时LED闪烁 */
void Alarm_Task_1ms(void);

/* 采样后调用：输入电压(mV)更新状态机 */
void Alarm_UpdateByVoltage_mV(uint16_t v_mV);

#endif
