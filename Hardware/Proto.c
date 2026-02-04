#include "Proto.h"
#include "UartDma.h"
#include "stm32f10x.h"
#include <string.h>
#include <stdio.h>
#include <stdarg.h>

// Handler 表：cmd -> 回调
static Proto_Handler_t s_handlers[256] = {0};

void Proto_RegisterHandler(uint8_t cmd, Proto_Handler_t cb)
{
    s_handlers[cmd] = cb;
}

void Proto_UnregisterHandler(uint8_t cmd)
{
    s_handlers[cmd] = 0;
}


/* ===== 统计 ===== */
static Proto_Stats_t s_pstats;

/* 可选：用板载 LED 演示（PC13，很多 F103 最小系统板都有） */
static void _led_init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE);
    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_13;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_Init(GPIOC, &GPIO_InitStructure);
    GPIO_SetBits(GPIOC, GPIO_Pin_13); /* 默认灭（PC13 低亮高灭，视板子而定） */
}

static void _led_set(uint8_t on)
{
    if (on) GPIO_ResetBits(GPIOC, GPIO_Pin_13);
    else    GPIO_SetBits(GPIOC, GPIO_Pin_13);
}

/* CRC16(Modbus) */
static uint16_t crc16_modbus(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFF;
    uint16_t i, j;

    for (i = 0; i < len; i++)
    {
        crc ^= data[i];
        for (j = 0; j < 8; j++)
        {
            if (crc & 0x0001) crc = (uint16_t)((crc >> 1) ^ 0xA001);
            else             crc = (uint16_t)(crc >> 1);
        }
    }
    return crc;
}

/* ===== 文本输出（优先 DMA 非阻塞，队列满则退化为阻塞） ===== */
static void _send_text(const char *s)
{
    if (!s) return;
    if (!UartDma_SendStringAsync(s))
        UartDma_SendString_Block(s);
}

static void _send_textf(const char *fmt, ...)
{
    char buf[200];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    _send_text(buf);
}

/* 发送一帧：AA 55 LEN CMD PAYLOAD CRC16 */
static void _send_frame(uint8_t cmd, const uint8_t *payload, uint8_t len)
{
    uint8_t buf[4 + 250 + 2];
    uint16_t p = 0;

    buf[p++] = PROTO_HEAD1;
    buf[p++] = PROTO_HEAD2;
    buf[p++] = len;
    buf[p++] = cmd;

    if (len && payload)
    {
        memcpy(&buf[p], payload, len);
        p += len;
    }

    /* CRC 对 LEN+CMD+PAYLOAD */
    uint16_t crc = crc16_modbus(&buf[2], (uint16_t)(2 + len));
    buf[p++] = (uint8_t)(crc & 0xFF);
    buf[p++] = (uint8_t)((crc >> 8) & 0xFF);

    if (!UartDma_SendBufAsync(buf, p))
        UartDma_SendBuf_Block(buf, p);
}

/* ===== 命令处理（二进制协议） =====
 * 设计点（面试好讲）：
 * - 可注册 handler 表：cmd -> 回调，让协议层像公司组件一样可扩展
 * - 内置命令也通过 RegisterHandler() 注册，便于统一管理/替换
 * - 分发/解析放在主循环（Proto_Task），ISR 只做搬运与置位，避免中断里跑复杂逻辑
 */

/* -------- 内置 handler（也可以被外部覆盖） -------- */
static void _h_ping(uint8_t cmd, const uint8_t *payload, uint8_t len)
{
    (void)payload; (void)len;
    const uint8_t ok = 0x01;
    _send_frame(cmd, &ok, 1);
}

static void _h_echo(uint8_t cmd, const uint8_t *payload, uint8_t len)
{
    _send_frame(cmd, payload, len);
}

static void _h_set_led(uint8_t cmd, const uint8_t *payload, uint8_t len)
{
    uint8_t ret = 0;
    if (len >= 1)
    {
        ret = payload[0] ? 1 : 0;
        _led_set(ret);
    }
    _send_frame(cmd, &ret, 1);
}

static void _h_get_ver(uint8_t cmd, const uint8_t *payload, uint8_t len)
{
    (void)payload; (void)len;
    const char ver[] = "UART+DMA+RB+IDLE+CLI v3";
    _send_frame(cmd, (const uint8_t*)ver, (uint8_t)(sizeof(ver) - 1));
}

/* 分发入口：优先走可注册 handler 表；未注册则返回错误 */
static void _on_frame(uint8_t cmd, const uint8_t *payload, uint8_t len)
{
    Proto_Handler_t cb = s_handlers[cmd];
    if (cb)
    {
        cb(cmd, payload, len);
        return;
    }

    /* 未注册命令：返回 0xFF 作为错误码 */
    const uint8_t err = 0xFF;
    _send_frame(cmd, &err, 1);
}

/* ===== CLI（行命令） ===== */
#define CLI_LINE_MAX  96
static char s_cli_line[CLI_LINE_MAX];
static uint8_t s_cli_len = 0;

static void _cli_reset(void)
{
    s_cli_len = 0;
    memset(s_cli_line, 0, sizeof(s_cli_line));
}

static void _cli_exec(const char *line)
{
    /* 简单命令解析：空格分割 */
    if (!line || !line[0]) return;

    if (strcmp(line, "help") == 0)
    {
        _send_text(
            "CLI:\r\n"
            "  help\r\n"
            "  stat\r\n"
            "  led 0|1\r\n"
            "  ver\r\n"
            "Binary proto: AA55 LEN CMD PAYLOAD CRC16\r\n");
        s_pstats.cli_lines_ok++;
        return;
    }

    if (strcmp(line, "ver") == 0)
    {
        _send_text("ver: UART+DMA+RB+IDLE+CLI v2\r\n");
        s_pstats.cli_lines_ok++;
        return;
    }

    if (strcmp(line, "stat") == 0)
    {
        UartDma_Stats_t us;
        Proto_Stats_t ps;
        UartDma_GetStats(&us);
        Proto_GetStats(&ps);

        _send_textf("RX moved=%lu bytes, IDLE=%lu HT=%lu TC=%lu\r\n",
                    us.rx_bytes_moved, us.rx_irq_idle, us.rx_irq_ht, us.rx_irq_tc);
        _send_textf("RB overflow=%lu bytes, RB max used=%u\r\n",
                    us.rb_overflow_bytes, us.rb_max_used);
        _send_textf("TX sent=%lu bytes, TX TC=%lu, TXQ ovf=%lu\r\n",
                    us.tx_bytes_sent, us.tx_irq_tc, us.tx_queue_overflow);
        _send_textf("Frames ok=%lu crc_err=%lu len_err=%lu sync_drop=%lu\r\n",
                    ps.frames_ok, ps.frames_crc_err, ps.frames_len_err, ps.bytes_dropped_sync);

        s_pstats.cli_lines_ok++;
        return;
    }

    if (strncmp(line, "led ", 4) == 0)
    {
        if (line[4] == '1')
        {
            _led_set(1);
            _send_text("led=1\r\n");
            s_pstats.cli_lines_ok++;
            return;
        }
        if (line[4] == '0')
        {
            _led_set(0);
            _send_text("led=0\r\n");
            s_pstats.cli_lines_ok++;
            return;
        }
    }

    _send_text("ERR: unknown cmd, try 'help'\r\n");
    s_pstats.cli_lines_err++;
}

static void _cli_feed_byte(uint8_t ch)
{
    if (ch == '\r' || ch == '\n')
    {
        /* 执行一行 */
        s_cli_line[s_cli_len] = '\0';
        if (s_cli_len > 0)
            _cli_exec(s_cli_line);
        _cli_reset();
        return;
    }

    /* 可打印字符才收 */
    if (ch < 0x20 || ch > 0x7E)
        return;

    if (s_cli_len < (CLI_LINE_MAX - 1))
    {
        s_cli_line[s_cli_len++] = (char)ch;
    }
    else
    {
        /* 行过长：丢弃并报错 */
        _cli_reset();
        _send_text("ERR: line too long\r\n");
        s_pstats.cli_lines_err++;
    }
}

void Proto_Init(void)
{
    memset(&s_pstats, 0, sizeof(s_pstats));
    _cli_reset();
    _led_init();

    /* 注册默认命令（外部可覆盖同 cmd） */
    memset(s_handlers, 0, sizeof(s_handlers));
    Proto_RegisterHandler(CMD_PING, _h_ping);
    Proto_RegisterHandler(CMD_ECHO, _h_echo);
    Proto_RegisterHandler(CMD_SET_LED, _h_set_led);
    Proto_RegisterHandler(CMD_GET_VER, _h_get_ver);
}

void Proto_GetStats(Proto_Stats_t *out)
{
    if (!out) return;
    *out = s_pstats;
}

void Proto_ResetStats(void)
{
    memset(&s_pstats, 0, sizeof(s_pstats));
}

/* ===== 解析主循环 =====
 * - 先调用 UartDma_Task() 把 DMA 增量搬到软件环形缓冲
 * - 再解析：
 *     1) 若看到 AA55，则按二进制协议解析
 *     2) 否则按 CLI 逐字节喂入（遇到 \r/\n 执行）
 */
void Proto_Task(void)
{
    UartDma_Task();

    while (UartDma_Available() > 0)
    {
        uint8_t b2[2];

        if (UartDma_Available() >= 2)
        {
            UartDma_Peek(b2, 2);
            if (b2[0] != PROTO_HEAD1 || b2[1] != PROTO_HEAD2)
            {
                /* 不是帧头：走 CLI */
                uint8_t ch;
                UartDma_Read(&ch, 1);
                _cli_feed_byte(ch);
                s_pstats.bytes_dropped_sync++;
                continue;
            }
        }
        else
        {
            /* 只有 1 字节：也按 CLI 喂 */
            uint8_t ch;
            UartDma_Read(&ch, 1);
            _cli_feed_byte(ch);
            s_pstats.bytes_dropped_sync++;
            continue;
        }

        /* 现在确认前两个字节是 AA55，按二进制协议 */
        if (UartDma_Available() < 4) return;

        uint8_t hdr[4];
        UartDma_Peek(hdr, 4);
        uint8_t len = hdr[2];
        uint8_t cmd = hdr[3];

        if (len > 250)
        {
            /* 长度异常：丢 1 字节重同步 */
            UartDma_Drop(1);
            s_pstats.frames_len_err++;
            continue;
        }

        uint16_t frame_len = (uint16_t)(2 + 1 + 1 + len + 2);
        if (UartDma_Available() < frame_len) return;

        uint8_t frame[4 + 250 + 2];
        UartDma_Read(frame, frame_len);

        uint16_t crc_calc = crc16_modbus(&frame[2], (uint16_t)(2 + len));
        uint16_t crc_recv = (uint16_t)frame[frame_len - 2] | ((uint16_t)frame[frame_len - 1] << 8);

        if (crc_calc != crc_recv)
        {
            /* CRC 错：快速自恢复
             * 这里已经把 frame_len 全 Read 出来了。策略：
             *   - 统计错误
             *   - 继续循环找下一帧（不会阻塞）
             * 更激进的做法是“回退并滑动窗口”，但实现更复杂。
             */
            s_pstats.frames_crc_err++;
            continue;
        }

        s_pstats.frames_ok++;
        _on_frame(cmd, &frame[4], len);
    }
}
