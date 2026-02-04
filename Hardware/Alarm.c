#include "Alarm.h"

#define ALARM_LED_RCC   RCC_APB2Periph_GPIOC
#define ALARM_LED_PORT  GPIOC
#define ALARM_LED_PIN   GPIO_Pin_13

static volatile SysState_t g_state = SYS_NORMAL;

static uint16_t g_th_mV  = 2000;  // 2.000V
static uint16_t g_hys_mV = 50;    // 0.050V

static uint16_t blink_cnt = 0;
static uint8_t  led_on = 0;

/* 0=非锁存（自动解除）；1=锁存（需ACK） */
static uint8_t g_latch = 0;

static void LED_Set(uint8_t on)
{
    /* PC13 多数板子低电平点亮 */
    if (on) GPIO_ResetBits(ALARM_LED_PORT, ALARM_LED_PIN);
    else    GPIO_SetBits(ALARM_LED_PORT, ALARM_LED_PIN);
}

void Alarm_Init(void)
{
    RCC_APB2PeriphClockCmd(ALARM_LED_RCC, ENABLE);

    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Pin = ALARM_LED_PIN;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_Init(ALARM_LED_PORT, &GPIO_InitStructure);

    LED_Set(0);
    g_state = SYS_NORMAL;
}

void Alarm_SetThreshold_mV(uint16_t th_mV)
{
    if (th_mV < 100)  th_mV = 100;
    if (th_mV > 3300) th_mV = 3300;
    g_th_mV = th_mV;
}

void Alarm_SetHys_mV(uint16_t hys_mV)
{
    if (hys_mV < 5)   hys_mV = 5;
    if (hys_mV > 500) hys_mV = 500;
    g_hys_mV = hys_mV;
}

uint16_t Alarm_GetThreshold_mV(void) { return g_th_mV;  }
uint16_t Alarm_GetHys_mV(void)       { return g_hys_mV; }
SysState_t Alarm_GetState(void)      { return g_state;  }

void Alarm_Ack(void)
{
    g_latch = 0;
    g_state = SYS_NORMAL;
    led_on = 0;
    LED_Set(0);
}

void Alarm_Task_1ms(void)
{
    if (g_state != SYS_ALARM) return;

    blink_cnt++;
    if (blink_cnt >= 500)
    {
        blink_cnt = 0;
        led_on = !led_on;
        LED_Set(led_on);
    }
}

void Alarm_UpdateByVoltage_mV(uint16_t v_mV)
{
    if (g_state == SYS_NORMAL)
    {
        if (v_mV >= g_th_mV)
        {
            g_state = SYS_ALARM;
            blink_cnt = 0;
            led_on = 1;
            LED_Set(1);
        }
    }
    else
    {
        if (g_latch) return;

        if (v_mV <= (uint16_t)(g_th_mV - g_hys_mV))
        {
            g_state = SYS_NORMAL;
            led_on = 0;
            LED_Set(0);
        }
    }
}
