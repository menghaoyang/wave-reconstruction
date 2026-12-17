#!/usr/bin/env python3
"""主动探测 WIT IMU（Modbus RTU 从站，请求-应答式）。

WIT modbus 驱动是"主站发读寄存器请求 -> 设备应答"的模式，
所以被动监听串口是完全静默的。本脚本主动按驱动同样的语义发请求。

用法:
    python3 tools/probe_modbus_imu.py [port] [baud ...]
"""
import sys
import time

import serial


def crc16_modbus(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc


def build_read(slave: int, start: int, count: int) -> bytes:
    body = bytes([slave, 0x03, (start >> 8) & 0xFF, start & 0xFF,
                  (count >> 8) & 0xFF, count & 0xFF])
    crc = crc16_modbus(body)
    return body + bytes([crc & 0xFF, (crc >> 8) & 0xFF])


def probe(port: str, baud: int, slave: int, start: int, count: int,
          seconds: float = 1.5) -> bool:
    print(f"\n=== {port} @ {baud}  slave={slave} start={start} n={count} ===")
    req = build_read(slave, start, count)
    print(f"  tx: {req.hex(' ')}")
    try:
        ser = serial.Serial(port, baud, timeout=0.15)
    except Exception as exc:  # noqa: BLE001
        print(f"  open failed: {exc}")
        return False

    rx_all = bytearray()
    frames = 0
    t0 = time.time()
    try:
        while time.time() - t0 < seconds:
            ser.reset_input_buffer()
            ser.write(req)
            ser.flush()
            deadline = time.time() + 0.25
            rx = bytearray()
            while time.time() < deadline:
                chunk = ser.read(64)
                if chunk:
                    rx.extend(chunk)
                    if len(rx) >= 5 + 2 * count:
                        break
            if rx:
                rx_all.extend(rx)
                frames += 1
    finally:
        ser.close()

    print(f"  replies={frames}  bytes={len(rx_all)}")
    if rx_all:
        print(f"  rx hex: {bytes(rx_all[:64]).hex(' ')}")
        return True
    print("  (device did not answer)")
    return False


def main() -> int:
    port = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyUSB0"
    bauds = [int(b) for b in sys.argv[2:]] or [9600, 115200, 230400]
    ok = []
    for baud in bauds:
        for slave in (80, 0x50, 1):
            if probe(port, baud, slave, 52, 12):
                ok.append((baud, slave))
                break
    print("\n=== summary ===")
    if ok:
        for baud, slave in ok:
            print(f"  ANSWERED at baud={baud} slave={slave}")
    else:
        print("  no baud/slave combination answered")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
