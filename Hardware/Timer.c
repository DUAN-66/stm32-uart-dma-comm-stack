#include "Timer.h"

static volatile uint8_t Flag_1ms = 0;
static volatile uint8_t Flag_Sample = 0;

static uint16_t SamplePeriod = 1000;   // ms
static uint16_t SampleCnt = 0;

void Timer_Init(void)
{
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);

    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
    TIM_TimeBaseStructure.TIM_Prescaler = 72 - 1;     // 72MHz / 72 = 1MHz
    TIM_TimeBaseStructure.TIM_Period = 1000 - 1;      // 1MHz / 1000 = 1kHz => 1ms
    TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM2, &TIM_TimeBaseStructure);

    TIM_ITConfig(TIM2, TIM_IT_Update, ENABLE);

    NVIC_InitTypeDef NVIC_InitStructure;
    NVIC_InitStructure.NVIC_IRQChannel = TIM2_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 2;
    NVIC_Init(&NVIC_InitStructure);

    TIM_Cmd(TIM2, ENABLE);
}

uint8_t Timer_GetFlag_1ms(void)
{
    if (Flag_1ms)
    {
        Flag_1ms = 0;
        return 1;
    }
    return 0;
}

void Timer_Task_1ms(void)
{
    SampleCnt++;
    if (SampleCnt >= SamplePeriod)
    {
        SampleCnt = 0;
        Flag_Sample = 1;
    }
}

uint8_t Timer_GetFlag_Sample(void)
{
    if (Flag_Sample)
    {
        Flag_Sample = 0;
        return 1;
    }
    return 0;
}

/* 新增：设置采样周期（ms），并立刻生效 */
void Timer_SetSamplePeriod(uint16_t period_ms)
{
    if (period_ms < 50)   period_ms = 50;
    if (period_ms > 5000) period_ms = 5000;

    SamplePeriod = period_ms;
    SampleCnt = 0;
}

uint16_t Timer_GetSamplePeriod(void)
{
    return SamplePeriod;
}

/* TIM2 中断 */
void TIM2_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM2, TIM_IT_Update) == SET)
    {
        Flag_1ms = 1;
        TIM_ClearITPendingBit(TIM2, TIM_IT_Update);
    }
}

