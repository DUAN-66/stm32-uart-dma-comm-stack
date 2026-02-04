#include "Serial.h"
#include "Timer.h"
#include "Alarm.h"
#include <string.h>
#include <stdlib.h>

/* 供 stm32f10x_it.c 的中断入口使用 */
char RxBuffer[64];
uint8_t RxIndex = 0;
uint8_t RxFlag = 0;

/* 从 main.c 取实时数据 */
extern uint16_t ADValue;
extern float Voltage;

/* ===== 基础发送 ===== */
void Serial_SendByte(uint8_t Byte)
{
    USART_SendData(USART1, Byte);
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);
}

void Serial_SendString(char *str)
{
    while (*str) Serial_SendByte((uint8_t)*str++);
}

void Serial_SendNum(uint16_t num)
{
    char buf[6];
    uint8_t i = 0;

    if (num == 0)
    {
        Serial_SendByte('0');
        return;
    }
    while (num > 0 && i < 5)
    {
        buf[i++] = (num % 10) + '0';
        num /= 10;
    }
    while (i--) Serial_SendByte(buf[i]);
}

void Serial_SendFloat3(float v)
{
    uint16_t ip, fp;
    if (v < 0) v = 0;

    ip = (uint16_t)v;
    fp = (uint16_t)(v * 1000.0f) % 1000;

    Serial_SendNum(ip);
    Serial_SendByte('.');
    Serial_SendByte((fp / 100) % 10 + '0');
    Serial_SendByte((fp / 10)  % 10 + '0');
    Serial_SendByte((fp / 1)   % 10 + '0');
}

static void Serial_Send_mV_As_V3(uint16_t mv)
{
    Serial_SendNum(mv / 1000);
    Serial_SendByte('.');
    Serial_SendByte((mv / 100) % 10 + '0');
    Serial_SendByte((mv / 10) % 10 + '0');
    Serial_SendByte((mv / 1) % 10 + '0');
}

/* ===== 初始化 ===== */
void Serial_Init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1 | RCC_APB2Periph_GPIOA, ENABLE);

    GPIO_InitTypeDef GPIO_InitStructure;

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    USART_InitTypeDef USART_InitStructure;
    USART_InitStructure.USART_BaudRate = 9600;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_Init(USART1, &USART_InitStructure);

    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);

    NVIC_InitTypeDef NVIC_InitStructure;
    NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
    NVIC_Init(&NVIC_InitStructure);

    USART_Cmd(USART1, ENABLE);
}

/* ===== 命令处理 ===== */
void Serial_Task(void)
{
    if (!RxFlag) return;
    RxFlag = 0;

    if (strcmp(RxBuffer, "HELP") == 0)
    {
        Serial_SendString("CMD: HELP STATUS GET SET T=xxx SET TH=x.xxx SET HYS=x.xxx ALARM ACK\r\n");
    }
    else if (strcmp(RxBuffer, "STATUS") == 0)
    {
        Serial_SendString("RUN OK\r\n");
        Serial_SendString("ADC=READY\r\n");
        Serial_SendString("OLED=READY\r\n");
        Serial_SendString("STATE=");
        Serial_SendString((Alarm_GetState() == SYS_ALARM) ? "ALARM\r\n" : "NORMAL\r\n");
    }
    else if (strcmp(RxBuffer, "GET") == 0)
    {
        Serial_SendString("AD=");
        Serial_SendNum(ADValue);

        Serial_SendString(" V=");
        Serial_SendFloat3(Voltage);

        Serial_SendString(" T=");
        Serial_SendNum(Timer_GetSamplePeriod());
        Serial_SendString("ms ");

        Serial_SendString("TH=");
        Serial_Send_mV_As_V3(Alarm_GetThreshold_mV());
        Serial_SendString(" ");

        Serial_SendString("HYS=");
        Serial_Send_mV_As_V3(Alarm_GetHys_mV());
        Serial_SendString(" ");

        Serial_SendString("STATE=");
        Serial_SendString((Alarm_GetState() == SYS_ALARM) ? "ALARM\r\n" : "NORMAL\r\n");
    }
    else if (strncmp(RxBuffer, "SET T=", 6) == 0)
    {
        int t = atoi(RxBuffer + 6);
        if (t >= 50 && t <= 5000)
        {
            Timer_SetSamplePeriod((uint16_t)t);
            Serial_SendString("OK T=");
            Serial_SendNum((uint16_t)t);
            Serial_SendString("\r\n");
        }
        else Serial_SendString("ERR RANGE(50~5000)\r\n");
    }
    else if (strncmp(RxBuffer, "SET TH=", 7) == 0)
    {
        float th_v = (float)atof(RxBuffer + 7);
        uint16_t th_mV = (uint16_t)(th_v * 1000.0f);
        Alarm_SetThreshold_mV(th_mV);

        Serial_SendString("OK TH=");
        Serial_Send_mV_As_V3(Alarm_GetThreshold_mV());
        Serial_SendString("\r\n");
    }
    else if (strncmp(RxBuffer, "SET HYS=", 8) == 0)
    {
        float hy_v = (float)atof(RxBuffer + 8);
        uint16_t hy_mV = (uint16_t)(hy_v * 1000.0f);
        Alarm_SetHys_mV(hy_mV);

        Serial_SendString("OK HYS=");
        Serial_Send_mV_As_V3(Alarm_GetHys_mV());
        Serial_SendString("\r\n");
    }
    else if (strcmp(RxBuffer, "ALARM ACK") == 0)
    {
        Alarm_Ack();
        Serial_SendString("OK ACK\r\n");
    }
    else
    {
        Serial_SendString("ERR CMD (send HELP)\r\n");
    }

    RxIndex = 0;
    memset(RxBuffer, 0, sizeof(RxBuffer));
}
