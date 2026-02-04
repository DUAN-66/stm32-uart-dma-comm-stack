# UART 压测脚本使用说明（配合本工程）

## 依赖
```bash
pip install pyserial
```

## 推荐压测命令（Echo 模式：可统计丢包率）
```bash
python uart_stress_test.py --port COM6 --baud 115200 --seconds 30 --pps 200 --mode echo
python uart_stress_test.py --port COM6 --baud 921600 --seconds 60 --pps 2000 --mode echo --noise 0.01 --jitter 0.002
```

参数说明：
- `--pps`：目标发包频率（packets per second）
- `--noise`：每帧发送前插入随机噪声字节的概率（0~1）
- `--jitter`：拆包分片之间的随机延时（秒）
- `--frag_max`：每次 write 的最大分片长度（越小越“碎”）

## 板端对照
在串口输入：
- `stat`：查看 frames_ok / frames_crc_err / ring_overflow_cnt / IRQ 计数等

## 常见定位
- `LossRate` 上升 + 板端 `ring_overflow_cnt` 增长：**主循环消费慢 / 环形缓冲太小**
- `CRC errors` 上升：**噪声太大 / 波特率不匹配 / 线材干扰**
- `HT/TC` 计数快速增长：**连续流（无空闲），DMA 半满/满在工作**
- `IDLE` 计数快速增长：**帧间有空闲，IDLE 在工作**
