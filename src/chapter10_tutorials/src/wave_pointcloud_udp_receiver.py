#!/usr/bin/env python3
"""C 机侧 UDP 点云接收节点：把 A 机生成端经网线发来的 UDP 帧还原为 ROS 话题。

背景：A 机（生成端）用 `wave_irregular_publisher.py` 的 UDP 输出把点云帧分块
发出，B/C 机（重建端）只需一个轻量接收节点即可，无需在重建机跑生成器。

线格式（对应生成端 `_serialize_cloud_to_udp`）：
    Header 28 B: <5I I I> = magic(0x4C49564F "LIVO"), frame_seq, total_chunks,
                 chunk_idx, n_points, stamp_sec, stamp_nsec
    Data <=1372 B: float32 [x1,y1,z1, x2,y2,z2, ...]
参数包（独立端口，默认 5001）：
    <I n_vals> + n_vals x <d>，扁平表 = n_comp x [amp, wl, period, dir_deg, phase0]

发布：
    /livox/lidar                 sensor_msgs/PointCloud2（xyz float32, 原 stamp）
    /wave/params_gen             Float32MultiArray [Hs_m, Tp_s, dir_deg]
    /wave/params_gen_components  Float64MultiArray（扁平分量表，可选）

设计要点：
  - 帧按 frame_seq 重组，缺块超时的帧**整帧丢弃**（绝不发半帧 —— 半帧会让重建端
    算出错误的波面）。
  - 用包内自带 stamp 作为 ROS 时间戳，保留 A 机的原始时间基准（跨机时钟差异
    对"域尺寸 vs 精度"这类相对比较无影响，但保留 origin 便于诊断）。
  - 多帧到达时只发最新帧，避免积压（重建端实时处理）。
"""

import argparse
import select
import socket
import struct
import threading
import time
from typing import Dict, List, Optional, Tuple

import numpy as np
import rospy
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Float32MultiArray, Float64MultiArray, MultiArrayDimension

MAGIC = 0x4C49564F  # "LIVO"
HDR_FMT = "<5I I I"
HDR_SIZE = struct.calcsize(HDR_FMT)  # 28


class FrameAssembler:
	"""按 frame_seq 重组分块帧；缺块或超时的帧整帧丢弃。"""

	def __init__(self, gap_timeout: float = 0.5):
		self.gap_timeout = gap_timeout
		self._parts: Dict[int, Dict[int, bytes]] = {}
		self._meta: Dict[int, Tuple[int, int, float]] = {}
		self._first_seen: Dict[int, float] = {}
		self.n_frames_ok = 0
		self.n_frames_drop = 0
		self.n_chunks = 0
		self.last_seq: Optional[int] = None
		self.seq_gaps = 0

	def feed(self, payload: bytes) -> Optional[Tuple[np.ndarray, float]]:
		"""喂入一个数据报；若能凑齐整帧则返回 (Nx3 float32, stamp_sec_float)。"""
		if len(payload) <= HDR_SIZE:
			return None
		magic, seq, total, idx, npts, sec, nsec = struct.unpack(
			HDR_FMT, payload[:HDR_SIZE]
		)
		if magic != MAGIC:
			return None
		now = time.time()
		self.n_chunks += 1
		d = self._parts.setdefault(seq, {})
		if idx not in d:
			d[idx] = payload[HDR_SIZE:]
		self._meta[seq] = (total, npts, sec + nsec * 1e-9)
		self._first_seen.setdefault(seq, now)
		if len(d) < total:
			return None
		# 凑齐 → 按 idx 顺序拼接
		raw = b"".join(d[i] for i in range(total) if i in d)
		npts_got = len(raw) // 12
		del self._parts[seq]
		self._meta.pop(seq, None)
		self._first_seen.pop(seq, None)
		if self.last_seq is not None and seq != self.last_seq + 1:
			self.seq_gaps += 1
		self.last_seq = seq
		if npts_got <= 0:
			return None
		self.n_frames_ok += 1
		pts = np.frombuffer(raw, dtype=np.float32, count=npts_got * 3).reshape(-1, 3)
		return pts, sec + nsec * 1e-9

	def sweep(self) -> None:
		"""丢弃长时间未凑齐的残缺帧（分块丢失时不发布半帧）。"""
		now = time.time()
		dead = [
			s for s, t in self._first_seen.items() if now - t > self.gap_timeout
		]
		for s in dead:
			self._parts.pop(s, None)
			self._meta.pop(s, None)
			self._first_seen.pop(s, None)
			self.n_frames_drop += 1


def _cloud_from_flat(pts: np.ndarray, stamp: rospy.Time, frame_id: str) -> PointCloud2:
	msg = PointCloud2()
	msg.header.stamp = stamp
	msg.header.frame_id = frame_id
	msg.height = 1
	msg.width = int(pts.shape[0])
	msg.fields = [
		PointField("x", 0, PointField.FLOAT32, 1),
		PointField("y", 4, PointField.FLOAT32, 1),
		PointField("z", 8, PointField.FLOAT32, 1),
	]
	msg.is_bigendian = False
	msg.point_step = 12
	msg.row_step = 12 * int(pts.shape[0])
	msg.is_dense = bool(np.isfinite(pts).all())
	msg.data = np.ascontiguousarray(pts, dtype=np.float32).tobytes()
	return msg


def _components_to_summary(flat: List[float]) -> Optional[List[float]]:
	"""由分量表 [amp, wl, period, dir, phase0] x N 推 Hs / Tp / 能量加权平均浪向。

	Hs = 4*sqrt(sum(amp_i^2/2))（正弦分量方差 = amp^2/2）；
	Tp 取振幅最大的分量的周期（与生成端 summary 的口径一致）；
	浪向取能量加权平均（角度用圆周平均，避免 0/360 断点）。
	"""
	if not flat or len(flat) % 5 != 0:
		return None
	a = np.asarray(flat, dtype=float).reshape(-1, 5)
	amp, period, ddeg = a[:, 0], a[:, 2], a[:, 3]
	var = float(np.sum(amp ** 2 / 2.0))
	if var <= 0.0:
		return None
	hs = 4.0 * float(np.sqrt(var))
	tp = float(period[int(np.argmax(amp))])
	w = amp ** 2
	rad = np.radians(ddeg)
	mean_dir = float(np.degrees(np.arctan2(np.sum(w * np.sin(rad)), np.sum(w * np.cos(rad)))))
	return [hs, tp, mean_dir]


class UdpCloudReceiver:
	def __init__(self) -> None:
		self.cloud_port = int(rospy.get_param("~cloud_port", 5000))
		self.params_port = int(rospy.get_param("~params_port", 5001))
		self.bind_ip = str(rospy.get_param("~bind_ip", "0.0.0.0"))
		self.topic = str(rospy.get_param("~topic", "/livox/lidar"))
		# 真值汇总（Float32 [Hs, Tp, Dir]）→ /wave/summary_gen。
		# 生态约定：/wave/summary_gen 是汇总（Float32）、/wave/params_gen 是分量表
		# （Float64）。CSV logger 与 eval 节点都从 /wave/summary_gen 取真值。
		self.summary_topic = str(rospy.get_param("~summary_topic", "/wave/summary_gen"))
		# 分量表透传（Float64）→ /wave/params_gen（供 eval 绘图用）
		self.components_topic = str(rospy.get_param("~components_topic", "/wave/params_gen"))
		self.publish_components = bool(rospy.get_param("~publish_components", True))
		self.frame_id = str(rospy.get_param("~frame_id", "livox_frame"))
		self.gap_timeout = float(rospy.get_param("~gap_timeout", 0.5))
		self.stats_period = float(rospy.get_param("~stats_period", 10.0))
		self.publish_stamp_source = str(
			rospy.get_param("~publish_stamp_source", "packet")
		).lower()

		self.pub_cloud = rospy.Publisher(self.topic, PointCloud2, queue_size=1)
		self.pub_params = rospy.Publisher(
			self.summary_topic, Float32MultiArray, queue_size=1
		)
		self.pub_comp = (
			rospy.Publisher(
				self.components_topic, Float64MultiArray, queue_size=1
			)
			if self.publish_components
			else None
		)

		self.asm = FrameAssembler(gap_timeout=self.gap_timeout)
		self._stop = threading.Event()
		self._sock_c: Optional[socket.socket] = None
		self._sock_p: Optional[socket.socket] = None
		self.n_params = 0
		self.last_hs = float("nan")

	def _open(self, port: int) -> socket.socket:
		s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
		s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
		s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 8 * 1024 * 1024)
		s.bind((self.bind_ip, port))
		s.setblocking(False)
		return s

	def run(self) -> None:
		self._sock_c = self._open(self.cloud_port)
		self._sock_p = self._open(self.params_port)
		rospy.loginfo(
			"[udp_recv] 监听 点云:%s:%d -> %s | 参数:%s:%d -> %s",
			self.bind_ip, self.cloud_port, self.topic,
			self.bind_ip, self.params_port, self.summary_topic,
		)
		socks = [self._sock_c, self._sock_p]
		last_stats = time.time()
		last_sweep = time.time()
		t0 = time.time()
		while not self._stop.is_set() and not rospy.is_shutdown():
			try:
				ready, _, _ = select.select(socks, [], [], 0.2)
			except (OSError, ValueError):
				break
			for s in ready:
				self._drain(s)
			now = time.time()
			if now - last_sweep > 0.1:
				self.asm.sweep()
				last_sweep = now
			if now - last_stats >= self.stats_period:
				self._log_stats(now - t0)
				last_stats = now
		self._close()

	def _drain(self, s: socket.socket) -> None:
		"""把该 socket 上当前所有可读数据报读干净（非阻塞）。"""
		while True:
			try:
				payload, _addr = s.recvfrom(65535)
			except (BlockingIOError, InterruptedError):
				return
			except OSError:
				return
			if s is self._sock_p:
				self._handle_params(payload)
			else:
				self._handle_cloud(payload)

	def _handle_cloud(self, payload: bytes) -> None:
		got = self.asm.feed(payload)
		if got is None:
			return
		pts, stamp_s = got
		# R3.12：L0 层计数（UDP 拼帧出口：点数直方图 + NaN 点数）
		try:
			from wave_layer_counters import LayerCounters
			_nan = int(np.sum(~np.isfinite(pts).all(axis=1)))
			LayerCounters.inst().bump("L0_udp", int(pts.shape[0]), nan=_nan)
		except Exception:
			pass
		if self.publish_stamp_source == "packet" and stamp_s > 0.0:
			st = rospy.Time.from_sec(float(stamp_s))
		else:
			st = rospy.Time.now()
		self.pub_cloud.publish(_cloud_from_flat(pts, st, self.frame_id))

	def _handle_params(self, payload: bytes) -> None:
		if len(payload) < 4:
			return
		(n_vals,) = struct.unpack("<I", payload[:4])
		if n_vals <= 0 or n_vals > 100000 or len(payload) != 4 + 8 * n_vals:
			return
		flat = list(struct.unpack("<%dd" % n_vals, payload[4:]))
		summary = _components_to_summary(flat)
		if summary is None:
			return
		self.n_params += 1
		self.last_hs = summary[0]
		msg = Float32MultiArray()
		msg.layout.dim = [
			MultiArrayDimension(label="Hs_gen_m,Tp_gen_s,Dir_gen_deg", size=3, stride=3)
		]
		msg.data = summary
		self.pub_params.publish(msg)
		if self.pub_comp is not None:
			mc = Float64MultiArray()
			n_comp = n_vals // 5
			mc.layout.dim = [
				MultiArrayDimension(label="components", size=n_comp, stride=n_vals),
				MultiArrayDimension(label="amp_wl_period_dir_phase0", size=5, stride=5),
			]
			mc.data = flat
			self.pub_comp.publish(mc)

	def _log_stats(self, elapsed: float) -> None:
		ok, drop, ch = self.asm.n_frames_ok, self.asm.n_frames_drop, self.asm.n_chunks
		tot = ok + drop
		rate = ok / elapsed if elapsed > 0 else 0.0
		loss = 100.0 * drop / tot if tot else 0.0
		rospy.loginfo(
			"[udp_recv] 帧 %d 好 / %d 丢 (%.1f%%) | %.2f fps | 分块 %d | seq 跳变 %d "
			"| 参数包 %d | Hs_gen=%.3f m",
			ok, drop, loss, rate, ch, self.asm.seq_gaps, self.n_params, self.last_hs,
		)

	def _close(self) -> None:
		for s in (self._sock_c, self._sock_p):
			try:
				if s is not None:
					s.close()
			except OSError:
				pass

	def stop(self) -> None:
		self._stop.set()


def main() -> None:
	ap = argparse.ArgumentParser(add_help=False)
	ap.add_argument("--cloud-port", type=int, default=None)
	ap.add_argument("--params-port", type=int, default=None)
	ap.add_argument("--topic", type=str, default=None)
	args, _unknown = ap.parse_known_args()

	rospy.init_node("wave_pointcloud_udp_receiver", anonymous=False)
	if args.cloud_port is not None:
		rospy.set_param("~cloud_port", args.cloud_port)
	if args.params_port is not None:
		rospy.set_param("~params_port", args.params_port)
	if args.topic is not None:
		rospy.set_param("~topic", args.topic)

	node = UdpCloudReceiver()
	rospy.on_shutdown(node.stop)
	node.run()


if __name__ == "__main__":
	main()
