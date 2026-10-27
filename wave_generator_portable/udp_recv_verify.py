#!/usr/bin/env python3
"""UDP 点云接收校验工具（C 机 / 重建端侧）。

解析生成端自定义的 "LIVO" 分块协议并统计每个端口收到的帧，用于验证
A→B / A→C 两条 UDP 链路是否各自正常，以及两路点云是否确实不同。

线格式（与 wave_irregular_publisher.py::_serialize_cloud_to_udp 对应）：
  Header 28 B：  <5I I I> = magic(0x4C49564F "LIVO"), frame_seq,
                 total_chunks, chunk_idx, n_points, stamp_sec, stamp_nsec
  Data  ≤1372 B：float32 [x1,y1,z1, x2,y2,z2, ...]

用法：
  # 同时监听两路，跑 30 s
  python3 udp_recv_verify.py --ports 5000,6000 --duration 30
  # 单端口
  python3 udp_recv_verify.py --ports 5000 --duration 20
"""
import argparse
import hashlib
import select
import socket
import struct
import time
from collections import defaultdict

MAGIC = 0x4C49564F           # "LIVO"
HDR_FMT = "<5I I I"
HDR_SIZE = struct.calcsize(HDR_FMT)   # 28


class PortStats:
    def __init__(self, port: int):
        self.port = port
        self.frames = {}          # frame_seq -> {idx: data}
        self.meta = {}            # frame_seq -> (total_chunks, n_points, ts)
        self.done = []            # 已完成帧 (frame_seq, n_points, ts, points_bytes)
        self.datagrams = 0
        self.bad = 0
        self.params_count = 0
        self.params_sig = None

    def feed(self, payload: bytes):
        # 参数包（端口 5001）：<I n_vals> + n_vals × <d>
        if len(payload) >= 4:
            (n_vals,) = struct.unpack("<I", payload[:4])
            if n_vals > 0 and n_vals < 100000 and len(payload) == 4 + 8 * n_vals:
                vals = struct.unpack("<%dd" % n_vals, payload[4:])
                self.params_count += 1
                self.params_sig = vals[:5]
                return "params"
        if len(payload) < HDR_SIZE:
            self.bad += 1
            return "short"
        magic, seq, total, idx, npts, sec, nsec = struct.unpack(
            HDR_FMT, payload[:HDR_SIZE])
        if magic != MAGIC:
            self.bad += 1
            return "magic"
        self.datagrams += 1
        self.frames.setdefault(seq, {})[idx] = payload[HDR_SIZE:]
        self.meta[seq] = (total, npts, sec + nsec * 1e-9)
        if len(self.frames[seq]) == total:
            data = b"".join(self.frames[seq][i] for i in range(total))
            del self.frames[seq]
            self.done.append((seq, npts, self.meta[seq][2], data))
            return "frame"
        return "chunk"

    def summary(self):
        n = len(self.done)
        if n == 0:
            return dict(port=self.port, frames=0, datagrams=self.datagrams,
                        bad=self.bad, params=self.params_count)
        # 用最近一帧估算点数与波面统计
        seq, npts, ts, data = self.done[-1]
        arr = struct.unpack("<%df" % (len(data) // 4), data)
        xs = arr[0::3]
        zs = arr[2::3]
        mz = sum(zs) / len(zs)
        var = sum((z - mz) ** 2 for z in zs) / len(zs)
        # 帧间去重：不同帧的字节哈希不同，可用于证明两路点云不同
        h = hashlib.sha1(data).hexdigest()[:12]
        dt = (self.done[-1][2] - self.done[0][2]) / max(1, n - 1)
        return dict(port=self.port, frames=n, datagrams=self.datagrams,
                    bad=self.bad, params=self.params_count,
                    n_points=npts, x_range=(min(xs), max(xs)),
                    z_mean=mz, z_std=(var ** 0.5), Hs_est=4 * (var ** 0.5),
                    frame_dt=dt, last_hash=h,
                    last_ts=time.strftime("%H:%M:%S", time.localtime(ts)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ports", default="5000,6000",
                    help="要监听的 UDP 端口（逗号分隔）。点云 5000，参数 5001 通常成对出现")
    ap.add_argument("--duration", type=float, default=30.0, help="监听时长 (s)")
    ap.add_argument("--bind", default="0.0.0.0")
    args = ap.parse_args()

    ports = [int(p) for p in args.ports.split(",") if p.strip()]
    socks = {}
    stats = {}
    for p in ports:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        # 关键：UDP 无流控，收包不及时会静默丢包。把缓冲区调大（目标 32 MB，
        # 内核上限允许多少用多少），否则高帧率下会大量丢块导致帧拼不齐。
        try:
            s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 32 * 1024 * 1024)
        except OSError:
            pass
        try:
            s.bind((args.bind, p))
        except OSError as e:
            print("绑定 %d 失败：%s" % (p, e))
            return 1
        s.setblocking(False)
        socks[p] = s
        stats[p] = PortStats(p)
        print("  端口 %-5d SO_RCVBUF = %.1f MB"
              % (p, s.getsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF) / 1048576.0))

    print("监听端口 %s  时长 %.0f s …" % (ports, args.duration))
    t_end = time.time() + args.duration
    # 用 select 多路复用：只在有数据时读取，避免逐 socket 超时轮询拖慢接收
    while time.time() < t_end:
        remain = t_end - time.time()
        if remain <= 0:
            break
        ready, _, _ = select.select(list(socks.values()), [], [], min(0.5, remain))
        for s in ready:
            while True:
                try:
                    payload, addr = s.recvfrom(65535)
                except BlockingIOError:
                    break
                except OSError:
                    break
                stats[s.getsockname()[1]].feed(payload)

    print()
    print("=" * 78)
    for p in ports:
        d = stats[p].summary()
        print("端口 %-5d  帧=%-6d 数据报=%-7d 坏包=%-4d 参数包=%d"
              % (d["port"], d["frames"], d["datagrams"], d["bad"], d["params"]))
        if d["frames"]:
            print("            点数/帧=%-6d x∈[%.1f, %.1f]  z均值=%.4f  z标准差=%.4f"
                  % (d["n_points"], d["x_range"][0], d["x_range"][1],
                     d["z_mean"], d["z_std"]))
            print("            等效 Hs=4σ=%.4f m   帧间隔=%.3f s   末帧哈希=%s"
                  % (d["Hs_est"], d["frame_dt"], d["last_hash"]))
        else:
            print("            （无完整帧；若只有 chunks，检查 MTU / 丢包）")
    print("=" * 78)
    ports_with = [p for p in ports if stats[p].done]
    if len(ports_with) >= 2:
        h1 = stats[ports_with[0]].summary().get("last_hash")
        h2 = stats[ports_with[1]].summary().get("last_hash")
        s1 = stats[ports_with[0]].summary().get("z_std")
        s2 = stats[ports_with[1]].summary().get("z_std")
        print("两路对比：哈希 %s vs %s  -> %s"
              % (h1, h2, "不同 ✓（点云确实独立）" if h1 != h2 else "相同 ✗"))
        if s1 is not None and s2 is not None:
            print("          z标准差 %.4f vs %.4f" % (s1, s2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
