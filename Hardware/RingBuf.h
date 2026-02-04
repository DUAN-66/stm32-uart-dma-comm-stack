#ifndef __RINGBUF_H
#define __RINGBUF_H

#include <stdint.h>

/* 简单环形缓冲（单生产者：中断写；单消费者：主循环读）
 * - 写入在 ISR/Task 都可，但建议 ISR 里只置位，搬运放到 Task
 * - 这里提供的实现是“无锁”版本：写端/读端分别更新各自指针
 */

typedef struct
{
    uint8_t *buf;
    uint16_t size;          /* 必须是 2 的幂可进一步优化；这里不强制 */
    volatile uint16_t w;    /* 写指针 */
    volatile uint16_t r;    /* 读指针 */
} RingBuf_t;

void     RingBuf_Init(RingBuf_t *rb, uint8_t *mem, uint16_t size);
uint16_t RingBuf_Available(const RingBuf_t *rb);
uint16_t RingBuf_Space(const RingBuf_t *rb);

uint16_t RingBuf_Write(RingBuf_t *rb, const uint8_t *data, uint16_t len);
uint16_t RingBuf_Read(RingBuf_t *rb, uint8_t *out, uint16_t len);
uint16_t RingBuf_Peek(const RingBuf_t *rb, uint8_t *out, uint16_t len);
void     RingBuf_Drop(RingBuf_t *rb, uint16_t len);

#endif
