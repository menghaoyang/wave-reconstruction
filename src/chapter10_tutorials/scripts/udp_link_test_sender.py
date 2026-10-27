#!/usr/bin/env python3
"""UDP 链路测试发送端（在 A 机生成端一侧运行）。

用生成端**完全相同的线格式**向目标机发合成点云帧与参数包，用于在不动真实
实验的前提下验证"A 机 到 重建机"的网线 UDP 通路是否干净（丢块/丢帧/顺序）。

线格式（与 wave_irregular_publisher.py::_serialize_cloud_to_udp 一致）：
    Header 28 B: <5I I I> = magic(0x4C49564F "LIVO"), frame_seq, total_chunks,
                 chunk_idx, n_points, stamp_sec, stamp_nsec
    Data <=1372 B: float32 [x1,y1,z1, ...]
参数包: <I n_vals> + n_vals x <d>（扁平 = n_comp x [amp, wl, period, dir, phase0]）

用法（在 A 机上）：
    python3 udp_link_test_sender.py --target 192.168.2.150 --duration 30
"""

import argparse
import math
import socket
import struct
import time

import numpy as np

MAGIC = 0x4C49564F
HDR_FMT = "<5I I I"
CHUNK_DATA_MAX = 1372


def build_field(
	n_points: int, length_x: float, width_y: float, hs: float, t: float,
	dir_deg: float = 45.0,
):
	"""合成一个随时间演化的斜向正弦波面（几何与真实场同量级，便于目视检查）。"""
	rng = np.random.RandomState(12345)
	x = rng.uniform(0.0, length_x, n_points)
	y = rng.uniform(0.0, width_y, n_points)
	tp = 5.1 * math.sqrt(max(hs, 1e-6))
	k = (2.0 * math.pi / (9.81 * tp ** 2 / (2.0 * math.pi))) * (1.0 / math.sqrt(2.0))
	th = math.radians(dir_deg)
	z = (hs / 4.0) * np.sin(
		k * (x * np.cos(th) + y * np.sin(th)) - 2.0 * math.pi * t / tp
	)
	return np.column_stack([x, y, z]).astype(np.float32)


def send_cloud(pts: np.ndarray, seq: int, tsec: float, sock: socket.socket, dst):
	data = np.ascontiguousarray(pts, dtype=np.float32).tobytes()
	n_per = (CHUNK_DATA_MAX // 12) * 12
	chunks = [data[i:i + n_per] for i in range(0, len(data), n_per)]
	sec = int(tsec)
	nsec = int((tsec - sec) * 1e9)
	for idx, c in enumerate(chunks):
		hdr = struct.pack(HDR_FMT, MAGIC, seq, len(chunks), idx, len(pts), sec, nsec)
		sock.sendto(hdr + c, dst)
	return len(chunks)


def send_params(pts_amp, sock: socket.socket, dst):
	flat = []
	for amp, wl, period, d, ph in pts_amp:
		flat.extend([float(amp), float(wl), float(period), float(d), float(ph)])
	payload = struct.pack("<I", len(flat))
	for v in flat:
		payload += struct.pack("<d", v)
	sock.sendto(payload, dst)


def main() -> None:
	ap = argparse.ArgumentParser()
	ap.add_argument("--target", default="192.168.2.150")
	ap.add_argument("--cloud-port", type=int, default=5000)
	ap.add_argument("--params-port", type=int, default=5001)
	ap.add_argument("--duration", type=float, default=30.0)
	ap.add_argument("--rate", type=float, default=10.0)
	ap.add_argument("--n-points", type=int, default=2500)
	ap.add_argument("--length-x", type=float, default=20.0)
	ap.add_argument("--width-y", type=float, default=20.0)
	ap.add_argument("--hs", type=float, default=2.0)
	ap.add_argument("--dir-deg", type=float, default=45.0)
	args = ap.parse_args()

	sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
	dst_c = (args.target, args.cloud_port)
	dst_p = (args.target, args.params_port)

	hs1, hs2 = args.hs * math.sqrt(0.7), args.hs * math.sqrt(0.3)
	tp1 = 5.1 * math.sqrt(args.hs)
	comps = [
		(math.sqrt(2.0) * hs1 / 4.0, 40.0, tp1, args.dir_deg, 0.0),
		(math.sqrt(2.0) * hs2 / 4.0, 160.0, 2.0 * tp1, args.dir_deg, 0.0),
	]
	print("[linktest] 目标 %s cloud=%d params=%d | %.1f Hz x %.0f s | %d 点/帧" % (
		args.target, args.cloud_port, args.params_port, args.rate, args.duration, args.n_points))

	t0 = time.time()
	seq = 0
	n_chunk_tot = 0
	next_t = t0
	while True:
		now = time.time()
		el = now - t0
		if el >= args.duration:
			break
		if now < next_t:
			time.sleep(min(0.005, next_t - now))
			continue
		next_t += 1.0 / args.rate
		pts = build_field(args.n_points, args.length_x, args.width_y, args.hs, el,
		                  args.dir_deg)
		n_chunk_tot += send_cloud(pts, seq, now, sock, dst_c)
		if seq % 10 == 0:
			send_params(comps, sock, dst_p)
		seq += 1
	print("[linktest] 发送完成：%d 帧 / %d 分块" % (seq, n_chunk_tot))


if __name__ == "__main__":
	main()
