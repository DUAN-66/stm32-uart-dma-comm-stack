#include "RingBuf.h"
#include <string.h>

void RingBuf_Init(RingBuf_t *rb, uint8_t *mem, uint16_t size)
{
    rb->buf = mem;
    rb->size = size;
    rb->w = 0;
    rb->r = 0;
}

uint16_t RingBuf_Available(const RingBuf_t *rb)
{
    uint16_t w = rb->w;
    uint16_t r = rb->r;
    if (w >= r) return (uint16_t)(w - r);
    return (uint16_t)(rb->size - (r - w));
}

uint16_t RingBuf_Space(const RingBuf_t *rb)
{
    /* 预留 1 字节区分满/空 */
    return (uint16_t)(rb->size - 1 - RingBuf_Available(rb));
}

static uint16_t _min_u16(uint16_t a, uint16_t b) { return (a < b) ? a : b; }

uint16_t RingBuf_Write(RingBuf_t *rb, const uint8_t *data, uint16_t len)
{
    uint16_t space = RingBuf_Space(rb);
    len = _min_u16(len, space);
    if (len == 0) return 0;

    uint16_t w = rb->w;
    uint16_t first = _min_u16(len, (uint16_t)(rb->size - w));
    memcpy(&rb->buf[w], data, first);

    if (len > first)
    {
        memcpy(&rb->buf[0], data + first, (uint16_t)(len - first));
    }

    rb->w = (uint16_t)((w + len) % rb->size);
    return len;
}

uint16_t RingBuf_Read(RingBuf_t *rb, uint8_t *out, uint16_t len)
{
    uint16_t avail = RingBuf_Available(rb);
    len = _min_u16(len, avail);
    if (len == 0) return 0;

    uint16_t r = rb->r;
    uint16_t first = _min_u16(len, (uint16_t)(rb->size - r));
    memcpy(out, &rb->buf[r], first);

    if (len > first)
    {
        memcpy(out + first, &rb->buf[0], (uint16_t)(len - first));
    }

    rb->r = (uint16_t)((r + len) % rb->size);
    return len;
}

uint16_t RingBuf_Peek(const RingBuf_t *rb, uint8_t *out, uint16_t len)
{
    uint16_t avail = RingBuf_Available(rb);
    len = _min_u16(len, avail);
    if (len == 0) return 0;

    uint16_t r = rb->r;
    uint16_t first = _min_u16(len, (uint16_t)(rb->size - r));
    memcpy(out, &rb->buf[r], first);

    if (len > first)
    {
        memcpy(out + first, &rb->buf[0], (uint16_t)(len - first));
    }
    return len;
}

void RingBuf_Drop(RingBuf_t *rb, uint16_t len)
{
    uint16_t avail = RingBuf_Available(rb);
    if (len > avail) len = avail;
    rb->r = (uint16_t)((rb->r + len) % rb->size);
}
