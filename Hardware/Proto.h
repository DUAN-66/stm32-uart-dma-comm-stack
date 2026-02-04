#ifndef __PROTO_H
#define __PROTO_H

#include <stdint.h>

/*
 * 二进制协议（适合放简历）：
 *   [0] 0xAA
 *   [1] 0x55
 *   [2] LEN        (payload 长度, 0~250)
 *   [3] CMD
 *   [4..] PAYLOAD  (LEN bytes)
 *   [..] CRC16     (对 LEN+CMD+PAYLOAD 计算，Modbus CRC16，小端)
 *
 * 同时支持“纯 ASCII CLI（以 \r/\n 结尾）”：
 *   help
 *   stat
 *   led 0|1
 *   ver
 *
 * 解析策略：
 *   - 若缓冲区起始是 AA55，则按二进制协议解析（抗粘包/拆包/噪声）
 *   - 否则把字节喂给 CLI 行缓冲，遇到换行执行命令
 */

#define PROTO_HEAD1  0xAA
#define PROTO_HEAD2  0x55

/* 示例命令 */
#define CMD_PING     0x01
#define CMD_ECHO     0x02
#define CMD_SET_LED  0x10
#define CMD_GET_VER  0x11

typedef struct
{
    uint32_t frames_ok;
    uint32_t frames_crc_err;
    uint32_t frames_len_err;
    uint32_t bytes_dropped_sync;  /* 找帧头时丢弃的字节数 */
    uint32_t cli_lines_ok;
    uint32_t cli_lines_err;
} Proto_Stats_t;

void Proto_Init(void);
void Proto_Task(void);

void Proto_GetStats(Proto_Stats_t *out);
void Proto_ResetStats(void);


// ===================== Handler 注册机制（更像公司通信组件） =====================
typedef void (*Proto_Handler_t)(uint8_t cmd, const uint8_t *payload, uint8_t len);

void Proto_RegisterHandler(uint8_t cmd, Proto_Handler_t cb);
void Proto_UnregisterHandler(uint8_t cmd);

#endif
