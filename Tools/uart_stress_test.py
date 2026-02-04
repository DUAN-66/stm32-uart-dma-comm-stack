#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
UART 上位机压测脚本（适配本工程 AA55 二进制协议）

目标（面试好讲）：
- 随机拆包：模拟粘包/拆包
- 随机间隔：模拟链路抖动
- 故意插入噪声：模拟干扰/乱码（板端应能自恢复重同步）
- 严格解析应答：CRC 校验 + 提取 seq，输出丢包率/吞吐/RTT(粗略)

依赖：
    pip install pyserial

使用示例：
    # Echo 压测（推荐，能算丢包率）
    python uart_stress_test.py --port COM6 --baud 115200 --seconds 30 --pps 200 --mode echo --noise 0.01 --jitter 0.002
    python uart_stress_test.py --port /dev/ttyUSB0 --baud 921600 --seconds 60 --pps 2000 --mode echo

    # Ping 压测（只看吞吐/应答数量）
    python uart_stress_test.py --port COM6 --baud 115200 --seconds 30 --pps 300 --mode ping

协议（与板端一致）：
    AA 55 LEN CMD PAYLOAD CRC16
    - LEN = payload 长度（不包含 CMD）
    - CRC16(Modbus) 对 [LEN, CMD, PAYLOAD] 计算，小端放末尾
"""

import argparse
import os
import random
import struct
import time
from collections import deque

import serial

HDR = b"\xAA\x55"

CMD_PING = 0x01
CMD_ECHO = 0x02


def crc16_modbus(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc & 0xFFFF


def build_frame(cmd: int, payload: bytes) -> bytes:
    ln = len(payload)  # LEN = payload length (NOT include CMD)
    body = bytes([ln, cmd]) + payload
    crc = crc16_modbus(body)
    return HDR + body + struct.pack('<H', crc)


def send_fragmented(ser: serial.Serial, frame: bytes, frag_min=1, frag_max=16, jitter=0.0):
    """随机拆分 frame 写入，模拟拆包/粘包"""
    i = 0
    n = len(frame)
    while i < n:
        step = random.randint(frag_min, frag_max)
        chunk = frame[i:i + step]
        ser.write(chunk)
        i += step
        if jitter > 0:
            time.sleep(random.random() * jitter)


class FrameParser:
    """增量解析 AA55 帧，输出 (cmd, payload, ok_crc)"""

    def __init__(self):
        self.buf = bytearray()

    def feed(self, data: bytes):
        if data:
            self.buf.extend(data)

    def _try_pop_one(self):
        # 找 AA55
        b = self.buf
        n = len(b)
        if n < 2:
            return None
        idx = b.find(HDR)
        if idx < 0:
            # 保留最后 1 字节，防止 AA 在末尾
            if n > 1:
                del b[:-1]
            return None
        if idx > 0:
            del b[:idx]

        if len(b) < 2 + 1 + 1 + 2:
            return None  # 还不够最小帧

        ln = b[2]
        cmd = b[3]
        frame_len = 2 + 1 + 1 + ln + 2
        if len(b) < frame_len:
            return None

        frame = bytes(b[:frame_len])
        del b[:frame_len]

        payload = frame[4:4 + ln]
        crc_recv = struct.unpack('<H', frame[-2:])[0]
        crc_calc = crc16_modbus(frame[2:-2])  # LEN+CMD+PAYLOAD
        return cmd, payload, (crc_recv == crc_calc)

    def pop_all(self):
        out = []
        while True:
            one = self._try_pop_one()
            if one is None:
                break
            out.append(one)
        return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', required=True)
    ap.add_argument('--baud', type=int, default=115200)
    ap.add_argument('--seconds', type=int, default=30)
    ap.add_argument('--pps', type=int, default=200, help='packets per second')
    ap.add_argument('--mode', choices=['echo', 'ping'], default='echo')
    ap.add_argument('--payload_max', type=int, default=32, help='echo payload max bytes (not include seq)')
    ap.add_argument('--noise', type=float, default=0.0, help='噪声概率 0~1（每帧发送前插入 1~4 个随机字节）')
    ap.add_argument('--jitter', type=float, default=0.0, help='拆包间隔抖动(秒)')
    ap.add_argument('--frag_max', type=int, default=16, help='单次 write 的最大分片长度')
    args = ap.parse_args()

    ser = serial.Serial(args.port, args.baud, timeout=0.001)
    ser.reset_input_buffer()
    ser.reset_output_buffer()

    parser = FrameParser()

    # 用 seq 统计丢包（echo 模式）
    seq_sent = 0
    seq_recv = set()
    rtt_q = deque()  # (seq, send_ts)
    rtt_samples = []

    sent_frames = 0
    sent_bytes = 0
    recv_frames_ok = 0
    recv_crc_err = 0
    recv_other_cmd = 0

    t0 = time.time()
    next_t = t0

    try:
        while True:
            now = time.time()
            if now - t0 >= args.seconds:
                break

            # 定时发送
            if now >= next_t:
                if args.mode == 'echo':
                    seq = seq_sent & 0xFFFFFFFF
                    # payload = [seq_u32_le] + random bytes
                    extra = os.urandom(random.randint(0, args.payload_max))
                    payload = struct.pack('<I', seq) + extra
                    frame = build_frame(CMD_ECHO, payload)
                    rtt_q.append((seq, now))
                    seq_sent += 1
                else:
                    frame = build_frame(CMD_PING, b'')

                # 噪声：随机插入 1~4 字节
                if args.noise > 0 and random.random() < args.noise:
                    ser.write(os.urandom(random.randint(1, 4)))

                send_fragmented(ser, frame, frag_min=1, frag_max=max(1, args.frag_max), jitter=args.jitter)

                sent_frames += 1
                sent_bytes += len(frame)

                # 目标 pps
                next_t += 1.0 / max(1, args.pps)

            # 读数据 + 解析
            data = ser.read(4096)
            if data:
                parser.feed(data)
                for cmd, payload, ok in parser.pop_all():
                    if not ok:
                        recv_crc_err += 1
                        continue
                    recv_frames_ok += 1

                    if args.mode == 'echo' and cmd == CMD_ECHO and len(payload) >= 4:
                        seq = struct.unpack('<I', payload[:4])[0]
                        seq_recv.add(seq)

                        # 粗略 RTT：找到同 seq 的发送时间
                        # rtt_q 里 seq 递增，依次弹出
                        while rtt_q:
                            s, ts = rtt_q[0]
                            if s == seq:
                                rtt_samples.append((now - ts) * 1000.0)
                                rtt_q.popleft()
                                break
                            # 发送太久没回（可能丢了），丢弃旧的
                            if s < seq:
                                rtt_q.popleft()
                                continue
                            break
                    else:
                        recv_other_cmd += 1

            # 微睡减少 CPU
            time.sleep(0.0002)

        dt = time.time() - t0

        # 统计丢包（echo 模式）
        if args.mode == 'echo':
            expected = seq_sent
            got = len(seq_recv)
            lost = expected - got
            loss_rate = (lost / expected * 100.0) if expected else 0.0
        else:
            expected = sent_frames
            got = recv_frames_ok
            lost = max(0, expected - got)
            loss_rate = (lost / expected * 100.0) if expected else 0.0

        def pct(p, q):
            return (p / q * 100.0) if q else 0.0

        print("==== UART Stress Result ====")
        print(f"Port: {args.port}  Baud: {args.baud}")
        print(f"Duration: {dt:.2f}s  Target PPS: {args.pps}")
        print(f"Mode: {args.mode}  NoiseProb: {args.noise}  Jitter: {args.jitter}s  FragMax: {args.frag_max}")
        print("--- TX ---")
        print(f"Sent frames: {sent_frames}")
        print(f"Sent bytes:  {sent_bytes}")
        print(f"TX Throughput: {sent_bytes / dt / 1024:.2f} KB/s")
        print("--- RX (Parsed) ---")
        print(f"Frames OK:   {recv_frames_ok}")
        print(f"CRC errors:  {recv_crc_err}  ({pct(recv_crc_err, recv_frames_ok + recv_crc_err):.2f}%)")
        print(f"Other cmd:   {recv_other_cmd}")
        print("--- Loss (based on echo seq or sent count) ---")
        print(f"Expected: {expected}")
        print(f"Received: {got}")
        print(f"Lost:     {lost}")
        print(f"LossRate: {loss_rate:.3f}%")

        if rtt_samples:
            rtt_samples.sort()
            p50 = rtt_samples[int(len(rtt_samples) * 0.50)]
            p95 = rtt_samples[int(len(rtt_samples) * 0.95)]
            print("--- RTT (rough, ms) ---")
            print(f"p50: {p50:.2f}  p95: {p95:.2f}  min: {rtt_samples[0]:.2f}  max: {rtt_samples[-1]:.2f}")

        print()
        print("板端对照：在串口输入 CLI：stat，可看到 frames_ok/crc_err/overflow/irq 次数等统计。")

    finally:
        ser.close()


if __name__ == '__main__':
    main()
