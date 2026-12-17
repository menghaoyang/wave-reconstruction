"""重建端数据落盘模块。"""

import csv
import glob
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

import wave_data_layout as layout


class ReconstructionDataRecorder:
	"""保存点云 bag（外部进程）与重建指标 CSV（异步线程）。"""

	RETENTION_CHECK_INTERVAL_SEC = 18000.0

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
		session_tag: str = "",
		segment_sec: float = 3600.0,
		bag_keep_days: float = 30.0,
		bag_free_target_gb: float = 100.0,
		csv_keep_days: float = 30.0,
	) -> None:
		self.enable = bool(enable)
		# ── R6.35：数据落盘按「日期目录 + 固定时长段」组织 ──────────────
		# 旧行为：每次启动建一个 <parent>/<YYYY-MM-DD_HHMMSS>/ 会话目录。
		# 问题：服务连续运行多天时，几天的数据全挤在同一个会话目录里
		#      （实测 2026-11-27_065003/ 内混有 11-27~12-01 四天数据）。
		# 新行为：
		#   目录 = <parent>/<YYYY-MM-DD>            按**段起点的日期**，跨午夜自动切
		#   文件 = <prefix>_<YYYYMMDD_HHMM>[_partNNN]<ext>
		#   每 segment_sec（默认 3600 s）另起一个文件，段内再按行数/体积切 part。
		self.segment_sec = max(60.0, float(segment_sec))
		self.bag_keep_days = max(1.0, float(bag_keep_days))
		self.bag_free_target_gb = max(1.0, float(bag_free_target_gb))
		self.csv_keep_days = max(1.0, float(csv_keep_days))
		self._retention_stop = threading.Event()
		self._retention_thread: Optional[threading.Thread] = None
		self.session_subdir_enable = bool(session_subdir_enable)
		self.session_dir = ""
		_seg0_start, _seg0_date, _seg0_tag = layout.segment_of(
			time.time(), self.segment_sec)
		self._seg_date0 = _seg0_date
		self._seg_tag0 = _seg0_tag
		self._csv_root = os.path.dirname(os.path.abspath(csv_path))
		self._bag_root = os.path.dirname(os.path.abspath(bag_path))
		self._csv_prefix = os.path.splitext(os.path.basename(csv_path))[0]
		self._bag_prefix = os.path.splitext(os.path.basename(bag_path))[0]
		self._csv_seg_tag = ""
		self._detail_seg_tag = ""
		self._bag_seg_tag = ""
		if bool(session_subdir_enable):
			self.session_dir = os.path.join(self._csv_root, _seg0_date)
			try:
				rospy.set_param("/wave/session_dir", self.session_dir)
			except Exception:
				pass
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

		# 启动前清理旧数据；CSV 固定保留约定天数，BAG 同时受保留天数和空闲容量约束。
		if self.session_subdir_enable:
			self._cleanup_csv_retention(self._csv_root, self.csv_keep_days)
			self._cleanup_bag_retention(
				self._bag_root,
				self.bag_keep_days,
				int(self.bag_free_target_gb * 1024 ** 3),
			)
			self._retention_thread = threading.Thread(
				target=self._retention_worker_loop,
				name="wave_data_retention",
				daemon=True,
			)
			self._retention_thread.start()

		if self.save_bag:
			self._start_bag_process()
		if self.save_csv:
			self._start_csv_writer()
			self._start_detail_csv_writer()

	@staticmethod
	def _parse_date_dir(name: str):
		try:
			return datetime.strptime(name, "%Y-%m-%d")
		except ValueError:
			return None

	@staticmethod
	def _folder_size_bytes(path: str) -> int:
		total = 0
		for root, _dirs, files in os.walk(path):
			for name in files:
				try:
					total += os.path.getsize(os.path.join(root, name))
				except OSError:
					pass
		return total

	@staticmethod
	def _cleanup_csv_retention(data_root: str, keep_days: float, now=None) -> int:
		if not os.path.isdir(data_root):
			return 0
		current = now or datetime.now()
		cutoff_date = current.date() - timedelta(days=keep_days)
		deleted = 0
		for name in sorted(os.listdir(data_root)):
			date_value = ReconstructionDataRecorder._parse_date_dir(name)
			if date_value is None or date_value.date() >= current.date():
				continue
			if date_value.date() < cutoff_date:
				target = os.path.join(data_root, name)
				try:
					size = ReconstructionDataRecorder._folder_size_bytes(target)
					shutil.rmtree(target)
					deleted += size
				except Exception as exc:
					try:
						rospy.logwarn("[wave][record] 清理旧 CSV 目录失败 %s: %s", target, exc)
					except Exception:
						pass
		return deleted

	@staticmethod
	def _cleanup_bag_retention(data_root: str, keep_days: float,
	                           min_free_bytes: int, now=None,
	                           disk_usage_fn=shutil.disk_usage,
	                           dir_size_fn=None) -> int:
		if not os.path.isdir(data_root):
			return 0
		current = now or datetime.now()
		cutoff_date = current.date() - timedelta(days=keep_days)
		folder_size = dir_size_fn or ReconstructionDataRecorder._folder_size_bytes
		dates = []
		for name in sorted(os.listdir(data_root)):
			date_value = ReconstructionDataRecorder._parse_date_dir(name)
			if date_value is not None:
				dates.append((date_value, name))

		deleted = 0
		for date_value, name in dates:
			if date_value.date() >= current.date():
				continue
			if date_value.date() < cutoff_date:
				target = os.path.join(data_root, name)
				if glob.glob(os.path.join(target, "*.active")):
					continue
				try:
					size = folder_size(target)
					shutil.rmtree(target)
					deleted += size
				except Exception as exc:
					try:
						rospy.logwarn("[wave][record] 清理旧 BAG 目录失败 %s: %s", target, exc)
					except Exception:
						pass

		free_bytes = disk_usage_fn(data_root).free
		effective_free = free_bytes + deleted
		if effective_free >= min_free_bytes:
			return deleted

		for date_value, name in dates:
			if date_value.date() >= current.date():
				continue
			target = os.path.join(data_root, name)
			if not os.path.isdir(target) or glob.glob(os.path.join(target, "*.active")):
				continue
			try:
				size = folder_size(target)
				shutil.rmtree(target)
				deleted += size
				effective_free += size
				if effective_free >= min_free_bytes:
					break
			except Exception as exc:
				try:
					rospy.logwarn("[wave][record] 清理 BAG 释放空间失败 %s: %s", target, exc)
				except Exception:
					pass
		return deleted

	def _retention_worker_loop(self) -> None:
		while not self._retention_stop.wait(self.RETENTION_CHECK_INTERVAL_SEC):
			try:
				self._cleanup_csv_retention(self._csv_root, self.csv_keep_days)
				self._cleanup_bag_retention(
					self._bag_root,
					self.bag_keep_days,
					int(self.bag_free_target_gb * 1024 ** 3),
				)
			except Exception:
				pass

	@staticmethod
	def _cleanup_old_sessions(data_root: str, keep_count: int, keep_days: float) -> None:
		"""清理 data_root 下的旧 session 子目录。

		保留策略（两个条件同时满足才删除，任一为 0 表示不限）：
		  keep_count : 保留最新的 N 个 session 目录（0=不限）
		  keep_days  : 保留最近 D 天内的 session 目录（0.0=不限）
		"""
		if not os.path.isdir(data_root):
			return
		# R6.35：目录已改为「日期」；同时兼容旧会话名，避免迁移期误删
		_pat = re.compile(r"^(\d{4}-\d{2}-\d{2}|\d{4}-\d{2}-\d{2}_\d{6})$")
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

	def _bag_path_for_segment(self, seg_tag: str) -> str:
		"""按段标签给出 bag 的完整路径（日期目录 + 带段标签的文件名）。

		日期**由段标签反推**（而不是重新取 time.time()），这样即使调用点跨过了
		段边界，目录与文件名里的日期也一定自洽。

		★ 同段内重复启动时**绝不能覆盖**：``rosbag record -O`` 遇到已存在目标会把
		旧数据顶掉（实测同一小时内重启两次，第一次录的 136 MB 被清零）。而
		``--split`` 会在 ``-O`` 名字后追加 ``_0/_1``，所以冲突检测必须用通配
		``<stem>*.bag*`` 覆盖全部派生文件（含 ``.active``）。
		"""
		import glob
		p = layout.parse_dated_name("%s_%s.bag" % (self._bag_prefix, seg_tag))
		date_str = (p["date"] if p else
		            layout.segment_of(time.time(), self.segment_sec)[1])
		d = (os.path.join(self._bag_root, date_str)
		     if self.session_subdir_enable else self._bag_root)
		for k in range(0, 10000):
			name = layout.filename_from_tag(
				self._bag_prefix, seg_tag,
				part=(None if k == 0 else k), ext=".bag")
			cand = os.path.join(d, name)
			stem = cand[:-len(".bag")]
			if not glob.glob(stem + "*.bag*"):
				return cand
		# 极端兜底：理论上到不了
		return os.path.join(d, "%s_%s_x%d.bag"
		                    % (self._bag_prefix, seg_tag, int(time.time())))

	def _stop_bag_process(self, timeout: float = 3.0) -> None:
		"""优雅停止 rosbag（SIGINT 让它写完 index，避免分片损坏）。"""
		proc = self._bag_proc
		if proc is None:
			return
		try:
			os.killpg(os.getpgid(proc.pid), signal.SIGINT)
			proc.wait(timeout=timeout)
		except Exception:
			try:
				os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
			except Exception:
				pass
		self._bag_proc = None

	def _start_bag_process(self) -> None:
		if not self.bag_external_process:
			rospy.logwarn("[wave][record] bag_external_process=false 当前未启用内部写 bag，已跳过")
			self.save_bag = False
			return
		try:
			seg_tag = layout.segment_of(time.time(), self.segment_sec)[2]
			self._bag_seg_tag = seg_tag
			self.bag_path = self._bag_path_for_segment(seg_tag)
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
			rospy.loginfo("[wave][record] rosbag record(pid=%d) -> %s topic=%s",
				self._bag_proc.pid, self.bag_path, self.bag_topic)
		except Exception as exc:
			self._bag_proc = None
			self.save_bag = False
			rospy.logerr("[wave][record] 启动 rosbag record 失败: %s", exc)

	def _ensure_bag_segment(self) -> None:
		"""R6.35：跨时间段时重启 rosbag，使每个 bag 文件只含一段（≤segment_sec）。

		为什么必须重启进程而不是只用 ``rosbag --split --duration``：
		``--split`` 生成的新分片叫 ``<prefix>_1.bag``，**名字里没有时间信息**，
		无法满足「文件名带日期」的要求。只有换 ``-O`` 目标才能让每段的名字都带
		自己的段标签。重启时用 SIGINT 优雅收尾，rosbag 会写完索引再退出。
		"""
		if not (self.enable and self.save_bag):
			return
		if self._bag_proc is None:
			return
		tag = layout.segment_of(time.time(), self.segment_sec)[2]
		if tag == self._bag_seg_tag:
			return
		rospy.loginfo("[wave][record] 时间段切换 %s -> %s，重启 rosbag",
			self._bag_seg_tag or "(初始)", tag)
		try:
			self._stop_bag_process()
		except Exception as exc:
			rospy.logwarn_throttle(10.0, "[wave][record] 停止旧 rosbag 失败: %s", exc)
		try:
			seg_tag = layout.segment_of(time.time(), self.segment_sec)[2]
			self._bag_seg_tag = seg_tag
			self.bag_path = self._bag_path_for_segment(seg_tag)
			self._ensure_parent_dir(self.bag_path)
			cmd = ["rosbag", "record", "-O", self.bag_path]
			if self.bag_use_lz4:
				cmd.append("--lz4")
			if self.bag_split_enable:
				cmd.extend(["--split", "--duration", str(self.bag_split_duration_sec)])
			cmd.append(self.bag_topic)
			self._bag_proc = subprocess.Popen(  # nosec B603
				cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
				preexec_fn=os.setsid,
			)
			rospy.loginfo("[wave][record] rosbag record 新段(pid=%d) -> %s",
				self._bag_proc.pid, self.bag_path)
		except Exception as exc:
			self._bag_proc = None
			rospy.logerr("[wave][record] 新段启动 rosbag 失败: %s", exc)

	# ------------------------------------------------------------------ CSV
	def _csv_path_for_segment(self, seg_tag: str) -> str:
		p = layout.parse_dated_name("%s_%s.csv" % (self._csv_prefix, seg_tag))
		date_str = (p["date"] if p else
		            layout.segment_of(time.time(), self.segment_sec)[1])
		d = (os.path.join(self._csv_root, date_str)
		     if self.session_subdir_enable else self._csv_root)
		return os.path.join(d, layout.filename_from_tag(
			self._csv_prefix, seg_tag, part=None, ext=".csv"))

	def _detail_path_for_segment(self, seg_tag: str) -> str:
		prefix = self._csv_prefix + "_detail"
		p = layout.parse_dated_name("%s_%s.csv" % (prefix, seg_tag))
		date_str = (p["date"] if p else
		            layout.segment_of(time.time(), self.segment_sec)[1])
		d = (os.path.join(self._csv_root, date_str)
		     if self.session_subdir_enable else self._csv_root)
		return os.path.join(d, layout.filename_from_tag(
			prefix, seg_tag, part=None, ext=".csv"))

	def _open_csv_file(self, seg_tag: str) -> bool:
		"""打开（或重开）该段的 metrics CSV，返回是否成功。"""
		try:
			self._close_csv_file()
			path = self._csv_path_for_segment(seg_tag)
			self._ensure_parent_dir(path)
			need_header = (not os.path.exists(path)) or os.path.getsize(path) == 0
			self.csv_path = path
			self._csv_fp = open(path, "a", newline="")
			self._csv_writer = csv.writer(self._csv_fp)
			if need_header:
				self._csv_writer.writerow([
					"timestamp_sec", "tide_m", "tp_spec_s", "hs_udp_m", "dir_deg",
					"roll_deg", "pitch_deg", "yaw_deg", "image_name",
				])
				self._csv_fp.flush()
			self._csv_seg_tag = seg_tag
			rospy.loginfo("[wave][record] csv -> %s", path)
			return True
		except Exception as exc:
			self._csv_fp = None
			self._csv_writer = None
			rospy.logerr("[wave][record] 打开 csv 失败: %s", exc)
			return False

	def _open_detail_file(self, seg_tag: str) -> bool:
		try:
			self._close_detail_file()
			path = self._detail_path_for_segment(seg_tag)
			self._ensure_parent_dir(path)
			need_header = (not os.path.exists(path)) or os.path.getsize(path) == 0
			self._detail_csv_path = path
			self._detail_csv_fp = open(path, "a", newline="")
			self._detail_csv_writer = csv.writer(self._detail_csv_fp)
			if need_header:
				self._detail_csv_writer.writerow([
					"timestamp_sec", "hs_sig_m", "a_sig_m", "n_probe",
					"hs_h13_m", "hm0_spec_m", "n_waves", "valid_probes",
					"fft_height_m", "fft_period_s", "fill_ratio", "heave_m",
				])
				self._detail_csv_fp.flush()
			self._detail_seg_tag = seg_tag
			rospy.loginfo("[wave][record] detail csv -> %s", path)
			return True
		except Exception as exc:
			self._detail_csv_fp = None
			self._detail_csv_writer = None
			rospy.logerr("[wave][record] 打开 detail csv 失败: %s", exc)
			return False

	def _close_csv_file(self) -> None:
		fp = self._csv_fp
		if fp is not None:
			try:
				fp.flush()
				fp.close()
			except Exception:
				pass
		self._csv_fp = None
		self._csv_writer = None

	def _close_detail_file(self) -> None:
		fp = self._detail_csv_fp
		if fp is not None:
			try:
				fp.flush()
				fp.close()
			except Exception:
				pass
		self._detail_csv_fp = None
		self._detail_csv_writer = None

	def _start_csv_writer(self) -> None:
		try:
			if not self._open_csv_file(self._seg_tag0):
				return
			self._csv_queue = queue.Queue(maxsize=self.csv_queue_size)
			self._csv_worker = threading.Thread(target=self._csv_worker_loop, daemon=True)
			self._csv_worker.start()
		except Exception as exc:
			rospy.logerr("[wave][record] 启动 csv 写线程失败: %s", exc)
			self._csv_fp = None
			self._csv_writer = None
			self._csv_queue = None
			self._csv_worker = None

	def _start_detail_csv_writer(self) -> None:
		try:
			if not self._open_detail_file(self._seg_tag0):
				return
			self._detail_csv_queue = queue.Queue(maxsize=self.csv_queue_size)
			self._detail_csv_worker = threading.Thread(
				target=self._detail_csv_worker_loop, daemon=True)
			self._detail_csv_worker.start()
		except Exception as exc:
			rospy.logerr("[wave][record] 启动 detail csv 写线程失败: %s", exc)
			self._detail_csv_fp = None
			self._detail_csv_writer = None
			self._detail_csv_queue = None
			self._detail_csv_worker = None

	def _csv_fp_flush_guard(self) -> None:
		"""切换段文件前把旧句柄 flush 掉，避免丢最后几条未刷盘的行。"""
		if self._csv_fp is not None:
			try:
				self._csv_fp.flush()
			except Exception:
				pass

	def _detail_fp_flush_guard(self) -> None:
		if self._detail_csv_fp is not None:
			try:
				self._detail_csv_fp.flush()
			except Exception:
				pass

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
				# R6.35：跨段时先切到新的日期目录/段文件
				_tag = layout.segment_of(time.time(), self.segment_sec)[2]
				if _tag != self._csv_seg_tag:
					self._csv_fp_flush_guard()
					self._open_csv_file(_tag)
				if self._csv_writer is not None:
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
				_tag = layout.segment_of(time.time(), self.segment_sec)[2]
				if _tag != self._detail_seg_tag:
					self._detail_fp_flush_guard()
					self._open_detail_file(_tag)
				if self._detail_csv_writer is not None:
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
		# R6.35：顺手驱动 bag 的段切换（每秒调用一次，开销可忽略）。
		# 放在这里而不是独立定时器，是为了不引入额外线程与新的启动顺序依赖。
		try:
			self._ensure_bag_segment()
		except Exception:
			pass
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
		self._retention_stop.set()
		if self._retention_thread is not None:
			try:
				self._retention_thread.join(timeout=2.0)
			except Exception:
				pass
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
