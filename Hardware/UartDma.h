#ifndef __UART_DMA_H
#define __UART_DMA_H

#include "stm32f10x.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
================================================================================
UART + DMA + 软件环形缓冲 + IDLE(空闲) + (可选) DMA HT/TC + 协议/CLI 上层解析
适配：STM32F103（StdPeriphLib）

【面试能讲清楚的关键点（写在这里便于复习）】

1) 时钟树怎么配？
   - USART1 在 APB2，总线时钟为 PCLK2。
   - 常见 F103 配置：SYSCLK=72MHz，APB2=72MHz，APB1=36MHz。
   - USART 波特率发生器基于 PCLKx（USART1 用 PCLK2，USART2/3 用 PCLK1）。
   - 你可以在断点查看 RCC->CFGR / SystemCoreClock / PCLK1/2 计算是否符合预期。

2) DMA 什么时候“触发”？
   - 当 USART 接收寄存器 DR 有新字节（RXNE 置位）且启用 USART_DMAReq_Rx，
     硬件会产生 DMA 请求，DMA 自动把 DR 拷贝到内存（无需 CPU）。
   - 循环模式 Circular：DMA 写到末尾会自动回到起始地址继续写。
   - HT/TC 中断：
       HT(half transfer)  ：写到缓冲区一半触发
       TC(transfer complete)：写到缓冲区末尾触发
     它们非常适合“连续流无空闲”的场景，保证不会一直等不到 IDLE。

3) FIFO/环形缓冲怎么防溢出？
   - 本模块分两级缓冲：
       (A) DMA 硬件缓冲 s_dma_rx_buf[]：容量小，循环写，绝不停止。
       (B) 软件环形缓冲 RingBuf：容量更大，供协议/CLI 解析消费。
   - 溢出来源：
       - 主循环消费太慢，RingBuf 空间不够。
       - 没及时把 DMA 增量搬到 RingBuf，导致“DMA 覆盖旧数据”。
   - 对策：
       - ISR 里只置位事件 + 统计，不做复杂解析（避免阻塞其它中断）。
       - 主循环高频调用 UartDma_Task() 搬运增量。
       - 统计 rb_overflow/max_rb_used，压测时量化丢包率。

4) ISR 里能/不能做什么？
   - 能做：清中断标志、读寄存器快照、置位标志、极少量内存拷贝（不建议大拷贝）
   - 不建议：printf、协议解析、耗时循环、访问慢外设（如 I2C OLED 大量刷屏）
   - 这里的设计：ISR 只置位 s_rx_pending，实际搬运在 UartDma_Task() 完成。

默认硬件映射（可改）
  USART1: PA9(TX) / PA10(RX)
  RX DMA : DMA1_Channel5 (USART1_RX)  [Circular]
  TX DMA : DMA1_Channel4 (USART1_TX)  [Normal, 发送队列驱动]

使用方式
  1) UartDma_Init(115200);
  2) while(1) { UartDma_Task(); Proto_Task(); ... }
  3) 协议/CLI 解析通过 UartDma_Read/Peek/Drop 从软件环形缓冲取数

================================================================================
*/

/* ===== 统计信息：用于压测/定位丢包 ===== */
typedef struct
{
    /* RX 链路 */
    uint32_t rx_bytes_moved;        /* 从 DMA 搬进软件环形缓冲的总字节 */
    uint32_t rx_irq_idle;           /* USART IDLE 次数 */
    uint32_t rx_irq_ht;             /* DMA 半传输次数 */
    uint32_t rx_irq_tc;             /* DMA 传输完成次数 */

    uint32_t rb_overflow_bytes;     /* 写入软件环形缓冲时因空间不足丢弃的字节数 */
    uint16_t rb_max_used;           /* 环形缓冲历史最大占用（字节） */

    /* TX 链路 */
    uint32_t tx_bytes_sent;         /* 通过 DMA/阻塞发送的总字节 */
    uint32_t tx_irq_tc;             /* TX DMA 完成次数 */
    uint32_t tx_queue_overflow;     /* 发送队列满导致丢帧次数 */
} UartDma_Stats_t;

/* ===== 断点调试快照：便于看寄存器定位乱码/丢包 ===== */
typedef struct
{
    uint32_t rcc_cfgr;

    uint16_t usart_sr;
    uint16_t usart_dr;
    uint16_t usart_brr;
    uint16_t usart_cr1;
    uint16_t usart_cr3;

    uint16_t dma_rx_cndtr;
    uint16_t dma_rx_ccr;
    uint16_t dma_tx_cndtr;
    uint16_t dma_tx_ccr;

    uint16_t rb_w;
    uint16_t rb_r;
    uint16_t rb_used;
} UartDma_DebugSnap_t;

/* ===== 初始化与任务 ===== */
void     UartDma_Init(uint32_t baud);
void     UartDma_Task(void); /* 主循环调用：把 DMA 增量搬到软件环形缓冲 */

/* ===== RX 环形缓冲 API ===== */
uint16_t UartDma_Available(void);
uint16_t UartDma_Read(uint8_t *out, uint16_t maxlen);
uint16_t UartDma_Peek(uint8_t *out, uint16_t maxlen);
void     UartDma_Drop(uint16_t len);

/* ===== TX API（推荐用 DMA 非阻塞） ===== */
uint8_t  UartDma_SendBufAsync(const uint8_t *buf, uint16_t len); /* 0=队列满，1=成功排队 */
uint8_t  UartDma_SendStringAsync(const char *s);

/* 仍保留阻塞发送（调试时方便，但不要在 ISR 里用） */
void     UartDma_SendByte_Block(uint8_t b);
void     UartDma_SendBuf_Block(const uint8_t *buf, uint16_t len);
void     UartDma_SendString_Block(const char *str);

/* ===== 统计/调试 ===== */
void     UartDma_GetStats(UartDma_Stats_t *out);
void     UartDma_ResetStats(void);
void     UartDma_DebugSnapshot(UartDma_DebugSnap_t *out);

/* ===== 中断入口（在 stm32f10x_it.c 里调用） ===== */
void     UartDma_USART1_IRQHandler(void);
void     UartDma_DMA1_Channel5_IRQHandler(void); /* RX DMA */
void     UartDma_DMA1_Channel4_IRQHandler(void); /* TX DMA */

#ifdef __cplusplus
}
#endif

#endif
