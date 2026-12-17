#!/usr/bin/env python3
"""探测串口上 WIT IMU 的原始字节流，判断协议与波特率。

用法:
    python3 tools/probe_serial_imu.py [port] [baud ...]

对每个波特率打开串口 2 秒，统计收到的字节数、出现的帧头(0x55)、
并打印前若干字节的十六进制, 用于确认设备实际在哪个波特率/协议上说话。
"""
import sys
import time

import serial


def probe(port: str, baud: int, seconds: float = 2.0) -> None:
    print(f"\n=== {port} @ {baud} ===")
    try:
        ser = serial.Serial(port, baud, timeout=0.2)
    except Exception as exc:  # noqa: BLE001
        print(f"  open failed: {exc}")
        return

    buf = bytearray()
    t0 = time.time()
    try:
        while time.time() - t0 < seconds:
            chunk = ser.read(256)
            if chunk:
                buf.extend(chunk)
    finally:
        ser.close()

    print(f"  bytes={len(buf)}")
    if not buf:
        print("  (silence)")
        return
    head = bytes(buf[:48])
    print(f"  head hex: {head.hex(' ')}")
    # WIT 标准协议帧头 0x55, modbus 常为 0x50 0x03 或 0x55 0x51/0x52/0x53
    n55 = buf.count(0x55)
    print(f"  0x55 count={n55}")
    # 尝试按 0x55 0x5x 切帧，看长度是否自洽
    frames = []
    i = 0
    while i < len(buf) - 1:
        if buf[i] == 0x55 and buf[i + 1] in (0x50, 0x51, 0x52, 0x53, 0x54):
            length = 11 if buf[i + 1] in (0x51, 0x52, 0x53) else 20
            if i + length <= len(buf):
                frames.append(bytes(buf[i:i + length]))
                i += length
                continue
        i += 1
    print(f"  parsed_wit_frames={len(frames)}")
    for f in frames[:3]:
        print(f"    {f.hex(' ')}")


def main() -> int:
    port = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyUSB0"
    bauds = [int(b) for b in sys.argv[2:]] or [9600, 115200, 230400]
    for baud in bauds:
        probe(port, baud)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
