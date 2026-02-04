#include "UartDma.h"
#include "RingBuf.h"
#include "stm32f10x_dma.h"
#include "stm32f10x_usart.h"
#include "stm32f10x_gpio.h"
#include "stm32f10x_rcc.h"
#include <string.h>

/* ===== DMA 硬件缓冲（循环写入） ===== */
#define UART_DMA_RX_BUF_SIZE   256
static uint8_t s_dma_rx_buf[UART_DMA_RX_BUF_SIZE];
static volatile uint16_t s_dma_last_pos = 0;

/* ===== 软件环形缓冲（给协议层解析） ===== */
#define UART_SW_RB_SIZE        1024
static uint8_t s_sw_rb_mem[UART_SW_RB_SIZE];
static RingBuf_t s_rb;

/* ===== RX 事件：ISR 只置位，搬运放到 Task ===== */
static volatile uint8_t s_rx_pending = 0;

/* ===== TX DMA 发送队列（非阻塞） =====
 * 思路：
 *   - 上层把要发的“整帧数据”复制到队列 slot
 *   - 若 tx_busy=0，则立刻启动 DMA TX
 *   - DMA TC 中断里续发下一帧
 *
 * 这样可以避免 printf/协议应答在主循环里阻塞，做压测时也更稳定。
 */
#define UART_TX_SLOT_SIZE      320
#define UART_TX_Q_DEPTH        8
static uint8_t  s_tx_q[UART_TX_Q_DEPTH][UART_TX_SLOT_SIZE];
static uint16_t s_tx_len[UART_TX_Q_DEPTH];
static volatile uint8_t  s_tx_head = 0;
static volatile uint8_t  s_tx_tail = 0;
static volatile uint8_t  s_tx_busy = 0;

/* ===== 统计 ===== */
static UartDma_Stats_t s_stats;

static void _uart_gpio_init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    GPIO_InitTypeDef GPIO_InitStructure;

    /* PA9  TX */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* PA10 RX */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &GPIO_InitStructure);
}

static void _uart_init(uint32_t baud)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);

    USART_InitTypeDef USART_InitStructure;
    USART_InitStructure.USART_BaudRate = baud;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_Init(USART1, &USART_InitStructure);

    /* 使能 DMA 请求（RX/TX） */
    USART_DMACmd(USART1, USART_DMAReq_Rx, ENABLE);
    USART_DMACmd(USART1, USART_DMAReq_Tx, ENABLE);

    /* 空闲中断（变长帧/有间隔时非常好用） */
    USART_ITConfig(USART1, USART_IT_IDLE, ENABLE);

    USART_Cmd(USART1, ENABLE);
}

static void _dma_rx_init(void)
{
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);

    DMA_InitTypeDef DMA_InitStructure;
    DMA_DeInit(DMA1_Channel5);

    DMA_InitStructure.DMA_PeripheralBaseAddr = (uint32_t)&USART1->DR;
    DMA_InitStructure.DMA_MemoryBaseAddr = (uint32_t)s_dma_rx_buf;
    DMA_InitStructure.DMA_DIR = DMA_DIR_PeripheralSRC;
    DMA_InitStructure.DMA_BufferSize = UART_DMA_RX_BUF_SIZE;
    DMA_InitStructure.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
    DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;
    DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
    DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte;
    DMA_InitStructure.DMA_Mode = DMA_Mode_Circular;
    DMA_InitStructure.DMA_Priority = DMA_Priority_VeryHigh;
    DMA_InitStructure.DMA_M2M = DMA_M2M_Disable;
    DMA_Init(DMA1_Channel5, &DMA_InitStructure);

    /* 半满/满中断：连续流无空闲时保底 */
    DMA_ITConfig(DMA1_Channel5, DMA_IT_HT, ENABLE);
    DMA_ITConfig(DMA1_Channel5, DMA_IT_TC, ENABLE);

    DMA_Cmd(DMA1_Channel5, ENABLE);
}

static void _dma_tx_init(void)
{
    /* USART1_TX: DMA1_Channel4 */
    DMA_InitTypeDef DMA_InitStructure;
    DMA_DeInit(DMA1_Channel4);

    DMA_InitStructure.DMA_PeripheralBaseAddr = (uint32_t)&USART1->DR;
    DMA_InitStructure.DMA_MemoryBaseAddr = (uint32_t)0; /* 启动时再填 */
    DMA_InitStructure.DMA_DIR = DMA_DIR_PeripheralDST;
    DMA_InitStructure.DMA_BufferSize = 0; /* 启动时再填 */
    DMA_InitStructure.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
    DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;
    DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
    DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte;
    DMA_InitStructure.DMA_Mode = DMA_Mode_Normal;
    DMA_InitStructure.DMA_Priority = DMA_Priority_Medium;
    DMA_InitStructure.DMA_M2M = DMA_M2M_Disable;
    DMA_Init(DMA1_Channel4, &DMA_InitStructure);

    DMA_ITConfig(DMA1_Channel4, DMA_IT_TC, ENABLE);
    DMA_Cmd(DMA1_Channel4, DISABLE);
}

static void _nvic_init(void)
{
    NVIC_InitTypeDef NVIC_InitStructure;

    /* USART1 IRQ */
    NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
    NVIC_Init(&NVIC_InitStructure);

    /* DMA1 Channel5 IRQ (RX) */
    NVIC_InitStructure.NVIC_IRQChannel = DMA1_Channel5_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
    NVIC_Init(&NVIC_InitStructure);

    /* DMA1 Channel4 IRQ (TX) */
    NVIC_InitStructure.NVIC_IRQChannel = DMA1_Channel4_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 2;
    NVIC_Init(&NVIC_InitStructure);
}

void UartDma_Init(uint32_t baud)
{
    RingBuf_Init(&s_rb, s_sw_rb_mem, UART_SW_RB_SIZE);

    memset(s_dma_rx_buf, 0, sizeof(s_dma_rx_buf));
    s_dma_last_pos = 0;
    s_rx_pending = 0;

    memset(&s_stats, 0, sizeof(s_stats));
    s_tx_head = s_tx_tail = 0;
    s_tx_busy = 0;

    _uart_gpio_init();
    _dma_rx_init();
    _dma_tx_init();
    _uart_init(baud);
    _nvic_init();
}

/* ===== 内部：启动一次 TX DMA（从队列头取） ===== */
static void _tx_kick_locked(void)
{
    if (s_tx_busy) return;
    if (s_tx_head == s_tx_tail) return; /* empty */

    uint8_t idx = s_tx_head;
    uint16_t len = s_tx_len[idx];
    if (len == 0) {
        /* 防御：丢弃 */
        s_tx_head = (uint8_t)((s_tx_head + 1) % UART_TX_Q_DEPTH);
        return;
    }

    s_tx_busy = 1;

    DMA_Cmd(DMA1_Channel4, DISABLE);
    DMA1_Channel4->CMAR  = (uint32_t)s_tx_q[idx];
    DMA1_Channel4->CNDTR = (uint32_t)len;
    DMA_ClearFlag(DMA1_FLAG_TC4 | DMA1_FLAG_TE4 | DMA1_FLAG_GL4);

    DMA_Cmd(DMA1_Channel4, ENABLE);
}

/* ===== 内部：计算 DMA 当前写入位置，并把新增数据写入软件环形缓冲 ===== */
static void _rx_move_from_dma_to_rb(void)
{
    /* 当前写到哪：BUF_SIZE - CNDTR */
    uint16_t dma_pos = (uint16_t)(UART_DMA_RX_BUF_SIZE - DMA_GetCurrDataCounter(DMA1_Channel5));
    if (dma_pos == s_dma_last_pos) return;

    uint16_t moved = 0;
    uint16_t expect = 0;

    if (dma_pos > s_dma_last_pos)
    {
        expect = (uint16_t)(dma_pos - s_dma_last_pos);
        moved  = RingBuf_Write(&s_rb, &s_dma_rx_buf[s_dma_last_pos], expect);
    }
    else
    {
        /* 回卷 */
        uint16_t part1 = (uint16_t)(UART_DMA_RX_BUF_SIZE - s_dma_last_pos);
        uint16_t part2 = dma_pos;

        expect = (uint16_t)(part1 + part2);
        moved  = RingBuf_Write(&s_rb, &s_dma_rx_buf[s_dma_last_pos], part1);
        if (part2 && (moved == part1))
            moved = (uint16_t)(moved + RingBuf_Write(&s_rb, &s_dma_rx_buf[0], part2));
    }

    s_dma_last_pos = dma_pos;

    s_stats.rx_bytes_moved += moved;
    if (moved < expect)
        s_stats.rb_overflow_bytes += (uint32_t)(expect - moved);

    /* 记录峰值占用 */
    {
        uint16_t used = RingBuf_Available(&s_rb);
        if (used > s_stats.rb_max_used) s_stats.rb_max_used = used;
    }
}

void UartDma_Task(void)
{
    if (!s_rx_pending) return;
    s_rx_pending = 0;

    _rx_move_from_dma_to_rb();
    /* TX：如果上层刚入队且 tx_busy=0，这里也可再 kick 一次（容错） */
    _tx_kick_locked();
}

/* ===== RX 环形缓冲 API ===== */
uint16_t UartDma_Available(void) { return RingBuf_Available(&s_rb); }
uint16_t UartDma_Read(uint8_t *out, uint16_t maxlen) { return RingBuf_Read(&s_rb, out, maxlen); }
uint16_t UartDma_Peek(uint8_t *out, uint16_t maxlen) { return RingBuf_Peek(&s_rb, out, maxlen); }
void     UartDma_Drop(uint16_t len) { RingBuf_Drop(&s_rb, len); }

/* ===== TX：DMA 非阻塞（推荐） ===== */
uint8_t UartDma_SendBufAsync(const uint8_t *buf, uint16_t len)
{
    if (!buf || len == 0) return 1;
    if (len > UART_TX_SLOT_SIZE) return 0;

    uint8_t next_tail = (uint8_t)((s_tx_tail + 1) % UART_TX_Q_DEPTH);
    if (next_tail == s_tx_head)
    {
        s_stats.tx_queue_overflow++;
        return 0; /* full */
    }

    memcpy(s_tx_q[s_tx_tail], buf, len);
    s_tx_len[s_tx_tail] = len;
    s_tx_tail = next_tail;

    _tx_kick_locked();
    return 1;
}

uint8_t UartDma_SendStringAsync(const char *s)
{
    if (!s) return 1;
    return UartDma_SendBufAsync((const uint8_t*)s, (uint16_t)strlen(s));
}

/* ===== TX（阻塞，调试用） ===== */
void UartDma_SendByte_Block(uint8_t b)
{
    USART_SendData(USART1, b);
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);
    s_stats.tx_bytes_sent++;
}

void UartDma_SendBuf_Block(const uint8_t *buf, uint16_t len)
{
    while (len--) UartDma_SendByte_Block(*buf++);
}

void UartDma_SendString_Block(const char *str)
{
    while (*str) UartDma_SendByte_Block((uint8_t)(*str++));
}

/* ===== 统计/调试 ===== */
void UartDma_GetStats(UartDma_Stats_t *out)
{
    if (!out) return;
    *out = s_stats;
}

void UartDma_ResetStats(void)
{
    memset(&s_stats, 0, sizeof(s_stats));
}

void UartDma_DebugSnapshot(UartDma_DebugSnap_t *out)
{
    if (!out) return;

    out->rcc_cfgr = RCC->CFGR;

    out->usart_sr  = (uint16_t)USART1->SR;
    out->usart_dr  = (uint16_t)USART1->DR;
    out->usart_brr = (uint16_t)USART1->BRR;
    out->usart_cr1 = (uint16_t)USART1->CR1;
    out->usart_cr3 = (uint16_t)USART1->CR3;

    out->dma_rx_cndtr = (uint16_t)DMA1_Channel5->CNDTR;
    out->dma_rx_ccr   = (uint16_t)DMA1_Channel5->CCR;
    out->dma_tx_cndtr = (uint16_t)DMA1_Channel4->CNDTR;
    out->dma_tx_ccr   = (uint16_t)DMA1_Channel4->CCR;

    out->rb_w = s_rb.w;
    out->rb_r = s_rb.r;
    out->rb_used = RingBuf_Available(&s_rb);
}

/* ===== 中断入口 ===== */
void UartDma_USART1_IRQHandler(void)
{
    /* IDLE：说明“RX 线空闲”，适合变长帧 */
    if (USART_GetITStatus(USART1, USART_IT_IDLE) == SET)
    {
        /* F1：读 SR 再读 DR 清除 IDLE */
        (void)USART1->SR;
        (void)USART1->DR;

        s_stats.rx_irq_idle++;
        s_rx_pending = 1;
    }
}

void UartDma_DMA1_Channel5_IRQHandler(void)
{
    /* 半传输/传输完成：连续流时保底 */
    if (DMA_GetITStatus(DMA1_IT_HT5) == SET)
    {
        DMA_ClearITPendingBit(DMA1_IT_HT5);
        s_stats.rx_irq_ht++;
        s_rx_pending = 1;
    }
    if (DMA_GetITStatus(DMA1_IT_TC5) == SET)
    {
        DMA_ClearITPendingBit(DMA1_IT_TC5);
        s_stats.rx_irq_tc++;
        s_rx_pending = 1;
    }
}

void UartDma_DMA1_Channel4_IRQHandler(void)
{
    if (DMA_GetITStatus(DMA1_IT_TC4) == SET)
    {
        DMA_ClearITPendingBit(DMA1_IT_TC4);
        DMA_Cmd(DMA1_Channel4, DISABLE);

        s_stats.tx_irq_tc++;

        /* 本帧发送完成：弹出队列头 */
        if (s_tx_head != s_tx_tail)
        {
            uint8_t idx = s_tx_head;
            s_stats.tx_bytes_sent += s_tx_len[idx];

            s_tx_len[idx] = 0;
            s_tx_head = (uint8_t)((s_tx_head + 1) % UART_TX_Q_DEPTH);
        }

        s_tx_busy = 0;
        _tx_kick_locked();
    }
}
