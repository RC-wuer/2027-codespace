#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""BR 底盘串口验帧脚本（只用 Python 标准库，不需要 ROS，也不需要 pyserial）。

用法：
    python3 frame_probe.py /dev/ttyACM0 --vx 0.2 --rate 20 --seconds 2
    python3 frame_probe.py /dev/ttyACM0 --listen          # 只监听应答

帧格式（与固件 User/uart7_protocol_receive.c 严格一致）：
    下发 10 字节：AA 55 | vx int16 小端 | vy int16 小端 | vw int16 小端 | 0D 0A   （值 = 物理量 × 1000）
    应答  5 字节：55 AA | action_success | 0A 0D
"""

import argparse
import os
import select
import struct
import sys
import termios
import time

HEAD = b"\xAA\x55"
TAIL = b"\x0D\x0A"

SPEEDS = {
    9600: termios.B9600,
    19200: termios.B19200,
    38400: termios.B38400,
    57600: termios.B57600,
    115200: termios.B115200,
    230400: termios.B230400,
    460800: termios.B460800,
    921600: termios.B921600,
}


def build_frame(vx_raw, vy_raw, vw_raw):
    """按固件协议组 10 字节速度帧。"""
    return HEAD + struct.pack("<h", vx_raw) + struct.pack("<h", vy_raw) + struct.pack("<h", vw_raw) + TAIL


def open_port(device, baud):
    fd = os.open(device, os.O_RDWR | os.O_NOCTTY)
    attrs = termios.tcgetattr(fd)
    speed = SPEEDS.get(baud, termios.B115200)
    attrs[0] = 0                                                    # iflag
    attrs[1] = 0                                                    # oflag
    attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL         # cflag: 8N1
    attrs[3] = 0                                                    # lflag: raw
    attrs[4] = speed
    attrs[5] = speed
    attrs[6][termios.VMIN] = 0
    attrs[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    termios.tcflush(fd, termios.TCIOFLUSH)
    return fd


def drain(fd):
    """读掉当前所有可读字节，返回 bytes。"""
    out = b""
    while True:
        r, _, _ = select.select([fd], [], [], 0)
        if not r:
            break
        chunk = os.read(fd, 256)
        if not chunk:
            break
        out += chunk
    return out


def hexs(data):
    return " ".join("{:02X}".format(b) for b in data)


def parse_replies(buf):
    """从字节流里抠出所有 55 AA xx 0A 0D，返回 (帧列表, 剩余缓冲, 丢弃字节数)。"""
    frames = []
    dropped = 0
    pos = 0
    while len(buf) - pos >= 5:
        if buf[pos:pos + 2] != b"\x55\xAA":
            pos += 1
            dropped += 1
            continue
        if buf[pos + 3:pos + 5] != b"\x0A\x0D":
            pos += 1
            dropped += 1
            continue
        frames.append(buf[pos:pos + 5])
        pos += 5
    return frames, buf[pos:], dropped


def main():
    ap = argparse.ArgumentParser(description="BR 底盘 10 字节速度帧探针")
    ap.add_argument("device", help="串口设备，例如 /dev/ttyACM0")
    ap.add_argument("--vx", type=float, default=0.0, help="速度通道 1（m/s），会被 ×1000")
    ap.add_argument("--vy", type=float, default=0.0, help="速度通道 2（m/s）")
    ap.add_argument("--wz", type=float, default=0.0, help="角速度（rad/s）")
    ap.add_argument("--rate", type=float, default=20.0, help="发送频率 Hz（默认 20）")
    ap.add_argument("--seconds", type=float, default=2.0, help="持续秒数，0 表示一直发")
    ap.add_argument("--baud", type=int, default=115200, help="对 USB CDC 无意义")
    ap.add_argument("--listen", action="store_true", help="不发帧，只打印收到的字节")
    args = ap.parse_args()

    vx_raw = int(round(args.vx * 1000.0))
    vy_raw = int(round(args.vy * 1000.0))
    vw_raw = int(round(args.wz * 1000.0))
    for name, value in (("vx", vx_raw), ("vy", vy_raw), ("vw", vw_raw)):
        if not -32768 <= value <= 32767:
            sys.exit("{} 超出 int16 范围：{}".format(name, value))

    frame = build_frame(vx_raw, vy_raw, vw_raw)
    print("设备      : {}".format(args.device))
    print("下发帧(10): {}".format(hexs(frame)))
    print("           AA 55 | vx={} | vy={} | vw={} | 0D 0A".format(vx_raw, vy_raw, vw_raw))

    fd = open_port(args.device, args.baud)
    period = 1.0 / args.rate if args.rate > 0 else 0.05
    buf = b""
    tx_count = 0
    rx_count = 0
    dropped_total = 0
    start = time.monotonic()

    try:
        while True:
            now = time.monotonic()
            elapsed = now - start
            if args.seconds > 0 and elapsed > args.seconds:
                break

            if not args.listen:
                os.write(fd, frame)
                tx_count += 1

            # 等一小会儿再看回包，避免空转
            select.select([fd], [], [], period if args.seconds > 0 else 0.0)
            buf += drain(fd)
            frames, buf, dropped = parse_replies(buf)
            dropped_total += dropped
            for one in frames:
                rx_count += 1
                print("应答  #{}: {}   (action_success={})".format(
                    rx_count, hexs(one), one[2]))

            if args.seconds == 0:
                time.sleep(period)
    except KeyboardInterrupt:
        pass
    finally:
        os.close(fd)

    print("---- 统计 ----")
    print("发送帧数: {}".format(tx_count))
    print("应答帧数: {}".format(rx_count))
    print("丢弃字节: {}".format(dropped_total))
    if not args.listen and tx_count > 0 and rx_count == 0:
        print("没有收到任何应答：检查设备名、固件版本、USB 线是否支持数据、板子是否在跑。")
    elif not args.listen and rx_count < tx_count:
        print("应答少于下发（属正常）：固件 CDC 忙时会丢应答。")


if __name__ == "__main__":
    main()
