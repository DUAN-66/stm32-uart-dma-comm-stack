#include "stm32f10x.h"
#include "Delay.h"
#include "OLED.h"
#include "UartDma.h"
#include "Proto.h"

/*
 * 演示工程：UART + DMA(循环) + 软件环形缓冲 + 空闲中断(IDLE) + (可选半满/满中断) + 协议解析
 *
 * 串口参数：USART1 115200 8N1
 * 协议格式：AA 55 LEN CMD PAYLOAD CRC16(modbus)
 *
 * 你可以用 PC 端按帧发送：
 *   PING:    AA 55 00 01 CRC16
 *   GET_VER: AA 55 00 11 CRC16
 *   SET_LED: AA 55 01 10 01 CRC16   (开灯)  / payload=00(关灯)
 *
 * 提示：CRC16 按 LEN+CMD+PAYLOAD 计算（小端附在末尾）
 */

int main(void)
{
    OLED_Init();
    OLED_Clear();
    OLED_ShowString(1, 1, "UART DMA RB");
    OLED_ShowString(2, 1, "PROTO READY");

    UartDma_Init(115200);
    Proto_Init();

    UartDma_SendString_Block("System Init OK");
    UartDma_SendString_Block("Proto: AA55 LEN CMD PAYLOAD CRC16");
    UartDma_SendString_Block("CLI: help/stat/led/ver");

    while (1)
    {
        /* 协议解析（内部会调用 UartDma_Task() 把 DMA 增量搬到环形缓冲） */
        Proto_Task();
    }
}
