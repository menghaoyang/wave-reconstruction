"""重建端数据落盘模块。"""

import csv
import os
import queue
import re
import shutil
import signal
import subprocess
import threading
import time
from datetime import datetime, timedelta
from typing import Optional

import rospy


class ReconstructionDataRecorder:
	"""保存点云 bag（外部进程）与重建指标 CSV（异步线程）。"""

	def __init__(
		self,
		enable: bool,
		bag_path: str,
		csv_path: str,
		bag_topic: str = "/livox/lidar",
		save_bag: bool = True,
		save_csv: bool = True,
		bag_external_process: bool = True,
		bag_use_lz4: bool = True,
		bag_split_enable: bool = True,
		bag_split_duration_sec: int = 600,
		csv_queue_size: int = 2048,
		csv_flush_interval_sec: float = 1.0,
		csv_flush_count: int = 20,
		session_subdir_enable: bool = True,
		session_keep_count: int = 0,
		session_keep_days: float = 0.0,
	) -> None:
		self.enable = bool(enable)
		# 每次启动自动创建带时间戳的子目录，防止重启后 bag 分片序号归零覆盖旧数据
		# 目录格式：<parent>/<YYYY-MM-DD_HHMMSS>/<filename>
		_session_subdir_enable = bool(session_subdir_enable)
		_data_root = os.path.dirname(os.path.abspath(csv_path))  # 以 csv 父目录为数据根目录
		if _session_subdir_enable:
			session_ts = datetime.now().strftime("%Y-%m-%d_%H%M%S")
			bag_path = os.path.join(
				os.path.dirname(os.path.abspath(bag_path)),
				session_ts,
				os.path.basename(bag_path),
			)
			csv_path = os.path.join(
				_data_root,
				session_ts,
				os.path.basename(csv_path),
			)
		self.bag_path = str(bag_path)
		self.csv_path = str(csv_path)
		self.bag_topic = str(bag_topic)
		self.save_bag = bool(save_bag)
		self.save_csv = bool(save_csv)
		self.bag_external_process = bool(bag_external_process)
		self.bag_use_lz4 = bool(bag_use_lz4)
		self.bag_split_enable = bool(bag_split_enable)
		self.bag_split_duration_sec = max(60, int(bag_split_duration_sec))
		self.csv_queue_size = max(16, int(csv_queue_size))
		self.csv_flush_interval_sec = max(0.1, float(csv_flush_interval_sec))
		self.csv_flush_count = max(1, int(csv_flush_count))
		self._bag_proc: Optional[subprocess.Popen] = None
		self._csv_fp = None
		self._csv_writer = None
		self._csv_queue: Optional[queue.Queue] = None
		self._csv_worker: Optional[threading.Thread] = None
		self._csv_stop = threading.Event()
		self._csv_dropped = 0
		self._csv_last_warn_t = 0.0
		# 详情 CSV（新增扩展列，独立文件）
		base, ext = os.path.splitext(self.csv_path)
		self._detail_csv_path = base + "_detail" + (ext if ext else ".csv")
		self._detail_csv_fp = None
		self._detail_csv_writer = None
		self._detail_csv_queue: Optional[queue.Queue] = None
		self._detail_csv_worker: Optional[threading.Thread] = None
		self._detail_csv_stop = threading.Event()
		self._detail_csv_dropped = 0

		if not self.enable:
			return

		# 启动前先清理旧 session 目录，防止磁盘占满
		if _session_subdir_enable and (_data_root) and (int(session_keep_count) > 0 or float(session_keep_days) > 0.0):
			self._cleanup_old_sessions(_data_root, int(session_keep_count), float(session_keep_days))

		if self.save_bag:
			self._start_bag_process()
		if self.save_csv:
			self._start_csv_writer()
			self._start_detail_csv_writer()

	@staticmethod
	def _cleanup_old_sessions(data_root: str, keep_count: int, keep_days: float) -> None:
		"""清理 data_root 下的旧 session 子目录。

		保留策略（两个条件同时满足才删除，任一为 0 表示不限）：
		  keep_count : 保留最新的 N 个 session 目录（0=不限）
		  keep_days  : 保留最近 D 天内的 session 目录（0.0=不限）
		"""
		if not os.path.isdir(data_root):
			return
		# session 目录名格式：YYYY-MM-DD_HHMMSS
		_pat = re.compile(r"^\d{4}-\d{2}-\d{2}_\d{6}$")
		candidates = sorted(
			[d for d in os.listdir(data_root) if _pat.match(d) and os.path.isdir(os.path.join(data_root, d))]
		)  # 字符串排序即时间升序
		if not candidates:
			return
		keep_set: set = set(candidates)  # 默认全保留
		# 按数量裁剪：保留末尾 keep_count 个
		if keep_count > 0 and len(candidates) > keep_count:
			keep_set &= set(candidates[-keep_count:])
		# 按时间裁剪：保留时间戳 >= now - keep_days 的
		if keep_days > 0.0:
			cutoff = datetime.now() - timedelta(days=keep_days)
			time_keep = set()
			for d in candidates:
				try:
					dt = datetime.strptime(d, "%Y-%m-%d_%H%M%S")
					if dt >= cutoff:
						time_keep.add(d)
				except ValueError:
					time_keep.add(d)  # 格式异常则保留，不误删
			keep_set &= time_keep
		to_delete = [d for d in candidates if d not in keep_set]
		for d in to_delete:
			target = os.path.join(data_root, d)
			try:
				shutil.rmtree(target)
				rospy.loginfo("[wave][record] 已清理旧 session 目录: %s", target)
			except Exception as exc:
				rospy.logwarn("[wave][record] 清理旧 session 目录失败 %s: %s", target, exc)

	def _ensure_parent_dir(self, file_path: str) -> None:
		parent = os.path.dirname(os.path.abspath(file_path))
		if parent:
			os.makedirs(parent, exist_ok=True)

	def _start_bag_process(self) -> None:
		if not self.bag_external_process:
			rospy.logwarn("[wave][record] bag_external_process=false 当前未启用内部写 bag，已跳过")
			self.save_bag = False
			return
		try:
			self._ensure_parent_dir(self.bag_path)
			cmd = ["rosbag", "record", "-O", self.bag_path]
			if self.bag_use_lz4:
				cmd.append("--lz4")
			if self.bag_split_enable:
				cmd.extend(["--split", "--duration", str(self.bag_split_duration_sec)])
			cmd.append(self.bag_topic)
			self._bag_proc = subprocess.Popen(  # nosec B603
				cmd,
				stdout=subprocess.DEVNULL,
				stderr=subprocess.DEVNULL,
				preexec_fn=os.setsid,
			)
			rospy.loginfo("[wave][record] rosbag record(pid=%d) -> %s topic=%s", self._bag_proc.pid, self.bag_path, self.bag_topic)
		except Exception as exc:
			self._bag_proc = None
			self.save_bag = False
			rospy.logerr("[wave][record] 启动 rosbag record 失败: %s", exc)

	def _start_csv_writer(self) -> None:
		try:
			self._ensure_parent_dir(self.csv_path)
			need_header = (not os.path.exists(self.csv_path)) or (os.path.getsize(self.csv_path) == 0)
			self._csv_fp = open(self.csv_path, "a", newline="")
			self._csv_writer = csv.writer(self._csv_fp)
			if need_header:
				self._csv_writer.writerow(
					[
						"timestamp_sec",
						"tide_m",
						"tp_spec_s",
						"hs_udp_m",
						"dir_deg",
						"roll_deg",
						"pitch_deg",
						"yaw_deg",
						"image_name",
					]
				)
				self._csv_fp.flush()
			self._csv_queue = queue.Queue(maxsize=self.csv_queue_size)
			self._csv_worker = threading.Thread(target=self._csv_worker_loop, daemon=True)
			self._csv_worker.start()
			rospy.loginfo("[wave][record] csv -> %s", self.csv_path)
		except Exception as exc:
			self._csv_fp = None
			self._csv_writer = None
			self._csv_queue = None
			self._csv_worker = None
			self.save_csv = False
			rospy.logerr("[wave][record] 打开 csv 失败: %s", exc)

	def _start_detail_csv_writer(self) -> None:
		try:
			self._ensure_parent_dir(self._detail_csv_path)
			need_header = (not os.path.exists(self._detail_csv_path)) or (os.path.getsize(self._detail_csv_path) == 0)
			self._detail_csv_fp = open(self._detail_csv_path, "a", newline="")
			self._detail_csv_writer = csv.writer(self._detail_csv_fp)
			if need_header:
				self._detail_csv_writer.writerow(
					[
						"timestamp_sec",
						"hs_sig_m",
						"a_sig_m",
						"n_probe",
						"hs_h13_m",
						"hm0_spec_m",
						"n_waves",
						"valid_probes",
						"fft_height_m",
						"fft_period_s",
						"fill_ratio",
						"heave_m",
					]
				)
				self._detail_csv_fp.flush()
			self._detail_csv_queue = queue.Queue(maxsize=self.csv_queue_size)
			self._detail_csv_worker = threading.Thread(target=self._detail_csv_worker_loop, daemon=True)
			self._detail_csv_worker.start()
			rospy.loginfo("[wave][record] detail csv -> %s", self._detail_csv_path)
		except Exception as exc:
			self._detail_csv_fp = None
			self._detail_csv_writer = None
			self._detail_csv_queue = None
			self._detail_csv_worker = None
			rospy.logerr("[wave][record] 打开 detail csv 失败: %s", exc)

	def _csv_worker_loop(self) -> None:
		if self._csv_writer is None or self._csv_fp is None or self._csv_queue is None:
			return
		last_flush = time.time()
		rows_since_flush = 0
		while (not self._csv_stop.is_set()) or (not self._csv_queue.empty()):
			try:
				row = self._csv_queue.get(timeout=0.2)
			except queue.Empty:
				row = None
			if row is not None:
				self._csv_writer.writerow(row)
				rows_since_flush += 1
			now_t = time.time()
			if ((now_t - last_flush) >= self.csv_flush_interval_sec) or (rows_since_flush >= self.csv_flush_count):
				self._csv_fp.flush()
				last_flush = now_t
				rows_since_flush = 0
		self._csv_fp.flush()

	def _detail_csv_worker_loop(self) -> None:
		if self._detail_csv_writer is None or self._detail_csv_fp is None or self._detail_csv_queue is None:
			return
		last_flush = time.time()
		rows_since_flush = 0
		while (not self._detail_csv_stop.is_set()) or (not self._detail_csv_queue.empty()):
			try:
				row = self._detail_csv_queue.get(timeout=0.2)
			except queue.Empty:
				row = None
			if row is not None:
				self._detail_csv_writer.writerow(row)
				rows_since_flush += 1
			now_t = time.time()
			if ((now_t - last_flush) >= self.csv_flush_interval_sec) or (rows_since_flush >= self.csv_flush_count):
				self._detail_csv_fp.flush()
				last_flush = now_t
				rows_since_flush = 0
		self._detail_csv_fp.flush()

	def write_pointcloud(self, cloud_msg) -> None:
		# 点云 bag 由外部 rosbag record 进程保存，主线程无需同步写盘。
		_ = cloud_msg

	def write_metrics(
		self,
		timestamp_sec: float,
		tide_m: float,
		tp_spec_s: float,
		hs_udp_m: float,
		dir_deg: float,
		roll_deg: float,
		pitch_deg: float,
		yaw_deg: float,
		image_name: str,
		hs_sig: float = float("nan"),
		a_sig_m: float = float("nan"),
		n_probe: int = 0,
		hs_h13: float = float("nan"),
		hm0_spec: float = float("nan"),
		n_waves: int = 0,
		valid_probes: int = 0,
		fft_height_m: float = float("nan"),
		fft_period_s: float = float("nan"),
		fill_ratio: float = float("nan"),
		heave_m: float = 0.0,
	) -> None:
		if (not self.enable) or (not self.save_csv) or (self._csv_queue is None):
			return
		try:
			row = [
				float(timestamp_sec),
				float(tide_m),
				float(tp_spec_s),
				float(hs_udp_m),
				float(dir_deg),
				float(roll_deg),
				float(pitch_deg),
				float(yaw_deg),
				str(image_name),
			]
			self._csv_queue.put_nowait(row)
		except queue.Full:
			self._csv_dropped += 1
			now_t = time.time()
			if now_t - self._csv_last_warn_t >= 5.0:
				self._csv_last_warn_t = now_t
				rospy.logwarn("[wave][record] csv 队列满，已丢弃 %d 行", self._csv_dropped)
		except Exception as exc:
			rospy.logwarn_throttle(5.0, "[wave][record] 写 csv 失败: %s", exc)
		# 同步写入详情 CSV
		self.write_detail_metrics(
			timestamp_sec, hs_sig, a_sig_m, n_probe,
			hs_h13, hm0_spec, n_waves, valid_probes,
			fft_height_m, fft_period_s, fill_ratio, heave_m,
		)

	def write_detail_metrics(
		self,
		timestamp_sec: float,
		hs_sig: float = float("nan"),
		a_sig_m: float = float("nan"),
		n_probe: int = 0,
		hs_h13: float = float("nan"),
		hm0_spec: float = float("nan"),
		n_waves: int = 0,
		valid_probes: int = 0,
		fft_height_m: float = float("nan"),
		fft_period_s: float = float("nan"),
		fill_ratio: float = float("nan"),
		heave_m: float = 0.0,
	) -> None:
		if (not self.enable) or (not self.save_csv) or (self._detail_csv_queue is None):
			return
		try:
			row = [
				float(timestamp_sec),
				float(hs_sig),
				float(a_sig_m),
				int(n_probe),
				float(hs_h13),
				float(hm0_spec),
				int(n_waves),
				int(valid_probes),
				float(fft_height_m),
				float(fft_period_s),
				float(fill_ratio),
				float(heave_m),
			]
			self._detail_csv_queue.put_nowait(row)
		except queue.Full:
			self._detail_csv_dropped += 1
		except Exception as exc:
			rospy.logwarn_throttle(5.0, "[wave][record] 写 detail csv 失败: %s", exc)

	def close(self) -> None:
		self._csv_stop.set()
		self._detail_csv_stop.set()
		for worker in (self._csv_worker, self._detail_csv_worker):
			if worker is not None:
				try:
					worker.join(timeout=2.0)
				except Exception:
					pass
		self._csv_worker = None
		self._detail_csv_worker = None

		if self._bag_proc is not None:
			try:
				os.killpg(os.getpgid(self._bag_proc.pid), signal.SIGINT)
				self._bag_proc.wait(timeout=3.0)
			except Exception:
				try:
					os.killpg(os.getpgid(self._bag_proc.pid), signal.SIGTERM)
				except Exception:
					pass
			self._bag_proc = None

		for fp_attr in ("_csv_fp", "_detail_csv_fp"):
			fp = getattr(self, fp_attr, None)
			if fp is not None:
				try:
					fp.close()
				except Exception:
					pass
			setattr(self, fp_attr, None)
		self._csv_writer = None
		self._detail_csv_writer = None
