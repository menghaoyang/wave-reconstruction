"""IMU 垂荡（heave）估计模块。

用途：在已知 IMU 的线加速度时序基础上，估计 IMU 安装点的瞬时垂向位移(heave)，
再按杠杆臂补到激光雷达所在位置。

安装方式与杠杆臂：
  - IMU 与 LiDAR 同在船艏（当前布置）：r ≈ 0，LiDAR 垂荡即 IMU 垂荡，不需杠杆臂，
    也避免了 105 m 杠杆对 pitch 噪声的百倍放大。
  - IMU 在船尾、LiDAR 在船艏（历史布置）：r = (L_x, L_y, L_z) 为体坐标系下 IMU→LiDAR
    的位移，需叠加杠杆臂引起的垂向位移。
  杠杆臂项优先由 ROS tf2（`wave_pose_tf.PoseTfBridge.lever_arm_heave_m`）按刚体变换链
  计算，不再使用小角度近似；此处保留的解析式仅作为无 TF 时的回退。

数学原理：
  对 a_z(t) = d²η/dt² 做去重力 + 高通(去常数偏置/低频漂移) + 频域两次积分：
    η(ω) = -A_z(ω) / ω²   (ω≠0；用 H(ω)= -1/ω² 替代时域 ∫∫)
  实际实现采用滚动 FFT 滑窗 + 巴特沃斯高通(>0.05 Hz)。

注意：
  - ROS 未提供垂荡（heave）补偿包；Noetic 只有姿态类包
    （imu_filter_madgwick / imu_complementary_filter）与 tf2，故积分部分保留自研实现，
    刚体杠杆臂改由 tf2 承担。
  - 输入加速度需为 IMU 本体测量的 z 分量并已扣除重力（sensor_msgs/Imu 中的
    `linear_acceleration.z` 通常未扣重力，需要根据当前姿态投影后扣除 g·cos(pitch)cos(roll)）。
"""

from collections import deque
from typing import Optional, Tuple

import numpy as np
try:
	from scipy.signal import butter, filtfilt  # type: ignore
	_HAS_SCIPY = True
except Exception:  # pragma: no cover
	_HAS_SCIPY = False


def lever_arm_heave_m(pitch_rad: float, roll_rad: float,
                      lever_arm_m: Tuple[float, float, float]) -> float:
	"""杠杆臂引起的垂向位移（小角度解析式，仅作无 TF 时的回退）。

	正 pitch(艏抬头) 使艏部上升；r 为体坐标系（x 艏向、y 左舷、z 向上）下
	IMU→LiDAR 的位移。
	"""
	lx, ly, _lz = lever_arm_m
	return float(lx * np.sin(pitch_rad) - ly * np.sin(roll_rad))


def resolve_lever_arm(
	mount_position: str,
	lever_x: float,
	lever_y: float,
	lever_z: float,
	bow_distance_m: float,
) -> Tuple[float, float, float]:
	"""解析 IMU→LiDAR 杠杆臂；显式给值优先，NaN 表示按安装位置自动推断。

	- IMU 与 LiDAR 同在船艏：默认 (0, 0, 0)
	- IMU 在船尾：默认 (bow_distance_m, 0, 0)，x 沿艏向
	"""
	pos = str(mount_position or "bow").strip().lower()
	pos = "stern" if pos in ("stern", "aft", "back", "tail") else "bow"
	default_x = float(bow_distance_m) if pos == "stern" else 0.0
	x = default_x if not np.isfinite(lever_x) else float(lever_x)
	y = 0.0 if not np.isfinite(lever_y) else float(lever_y)
	z = 0.0 if not np.isfinite(lever_z) else float(lever_z)
	return (x, y, z)


class ImuHeaveEstimator:
	"""频域两次积分估计垂荡，并用姿态杠杆臂得到激光雷达处的位移。

	参数：
	  fs                : IMU 采样率 (Hz)，仅用于初始化默认窗口大小；运行期会用实际时间戳覆盖。
	  window_sec        : FFT 滑窗长度（秒），建议 8~16s（≥最大波周期的 2 倍）。
	  highpass_hz       : 高通截止 (Hz)，建议 0.04~0.06（去除 IMU 漂移与潮位长周期）。
	  gravity           : 当地重力加速度 (m/s²)。
	  remove_gravity    : True 时按当前姿态 (roll, pitch) 投影后扣除 g 分量。
	  lever_arm_m       : (L_x, L_y, L_z)，IMU 到 LiDAR 的体坐标位移；
	                      x 轴沿艏向、y 沿左舷、z 沿艉上方向。IMU 与 LiDAR 同处船艏时取 0。
	"""

	def __init__(
		self,
		fs: float = 100.0,
		window_sec: float = 12.0,
		highpass_hz: float = 0.05,
		gravity: float = 9.81,
		remove_gravity: bool = True,
		lever_arm_m: Tuple[float, float, float] = (105.0, 0.0, 0.0),
		n_modes: int = 3,
	) -> None:
		self.fs = float(fs)
		self.window_sec = float(window_sec)
		self.highpass_hz = float(highpass_hz)
		self.gravity = float(gravity)
		self.remove_gravity = bool(remove_gravity)
		self.n_modes = int(max(1, n_modes))
		self.lever_arm_m = (float(lever_arm_m[0]), float(lever_arm_m[1]), float(lever_arm_m[2]))
		# 时间戳-加速度双队列；用相对时间 + 等距插值
		self._buf_t: deque = deque()
		self._buf_a: deque = deque()
		self._buf_pr: deque = deque()  # (pitch_rad, roll_rad)
		# 缓冲长度：window_sec 是输出对应的"主"窗口，再额外保留 12s 的 warmup history
		# 让 IIR 滤波器的瞬态在到达末端前充分衰减。
		self._max_len = int(max(64, 1000.0 * (self.window_sec + 12.0)))

	def reset(self) -> None:
		self._buf_t.clear()
		self._buf_a.clear()
		self._buf_pr.clear()

	def push(self, t: float, az_meas: float, pitch_rad: float, roll_rad: float) -> None:
		"""喂入一帧 IMU：t(s) / linear_accel.z(m/s²) / 当前姿态。"""
		if not (np.isfinite(t) and np.isfinite(az_meas)):
			return
		# 扣除重力分量：在小角度下 a_world_z ≈ a_meas - g·cos(pitch)·cos(roll)
		if self.remove_gravity:
			az = float(az_meas - self.gravity * np.cos(pitch_rad) * np.cos(roll_rad))
		else:
			az = float(az_meas)
		self._buf_t.append(float(t))
		self._buf_a.append(az)
		self._buf_pr.append((float(pitch_rad), float(roll_rad)))
		while len(self._buf_t) > self._max_len:
			self._buf_t.popleft(); self._buf_a.popleft(); self._buf_pr.popleft()

	@staticmethod
	def _butter_hp4(x: np.ndarray, dt: float, fc_hz: float) -> np.ndarray:
		"""4 阶巴特沃斯高通 + filtfilt 零相位。

		若 scipy 不可用则退化为去均值 + 去线性趋势。
		"""
		x = np.asarray(x, dtype=np.float64)
		if x.size < 16 or fc_hz <= 0:
			return x.copy()
		if _HAS_SCIPY:
			fs = 1.0 / dt
			nyq = 0.5 * fs
			wn = float(np.clip(fc_hz / nyq, 1e-4, 0.999))
			b, a = butter(4, wn, btype="highpass")
			# padlen 默认是 3*max(len(a),len(b))-1=11 太小；用 N//3 增强边界稳定
			pad = max(11, min(len(x) - 1, len(x) // 3))
			return filtfilt(b, a, x, padlen=pad, padtype="odd")
		# 退化：去均值 + 去线性趋势
		y = x - float(np.mean(x))
		idx = np.arange(y.size, dtype=np.float64)
		slope = float(np.polyfit(idx, y, 1)[0])
		return y - slope * idx

	def estimate(self, lever_heave_m: Optional[float] = None) -> Tuple[float, float, float]:
		"""返回 (heave_imu_m, heave_lidar_m, fs_eff_hz)。

		heave_imu_m   : IMU 安装点的瞬时垂向位移（m），围绕 0 振荡
		heave_lidar_m : 叠加杠杆臂后激光雷达处的瞬时垂向位移（m）
		fs_eff_hz     : 实际有效采样率（用于诊断）

		lever_heave_m 由 ROS tf2 刚体变换链算出的杠杆臂垂向位移；缺省时回退到
		小角度解析式 L_x·sin(pitch) - L_y·sin(roll)。
		"""
		n = len(self._buf_t)
		if n < 32:
			return float("nan"), float("nan"), 0.0
		t = np.fromiter(self._buf_t, dtype=np.float64, count=n)
		a = np.fromiter(self._buf_a, dtype=np.float64, count=n)
		dt_arr = np.diff(t)
		dt_arr = dt_arr[(dt_arr > 0.0) & (dt_arr < 1.0)]
		if dt_arr.size < 8:
			return float("nan"), float("nan"), 0.0
		fs_eff = 1.0 / float(np.median(dt_arr))
		# 等距重采样（线性插值）
		t0, t1 = t[0], t[-1]
		n_uni = int(max(64, (t1 - t0) * fs_eff))
		if n_uni < 64:
			return float("nan"), float("nan"), fs_eff
		tu = np.linspace(t0, t1, n_uni)
		au = np.interp(tu, t, a)
		# 处理整个缓冲（已被 _max_len 限制为 window_sec+12s）
		N = au.size
		dt = 1.0 / fs_eff
		# === 主频跟踪 + 多正弦最小二乘拟合 ===
		# 优点：解析地在 t_now 处求值，不受 FFT 端点伪影影响；对任意周期均稳健。
		# 步骤：
		#   1) 加 Hann 窗后 FFT，找前 K 个频率峰（>highpass）
		#   2) 抛物插值精确化每个频率
		#   3) 在原始（未加窗）au 上做 LSQ 拟合 a_k·cos(ω_k t) + b_k·sin(ω_k t)
		#   4) 由 η = -a/ω² 得到位移系数；解析地在 t_now 处求值
		win = 0.5 - 0.5 * np.cos(2.0 * np.pi * np.arange(N) / max(1, N - 1))
		A_f = np.fft.rfft(au * win)
		freqs = np.fft.rfftfreq(N, d=dt)
		mag = np.abs(A_f)
		fmin = self.highpass_hz
		valid_idx = np.where(freqs > fmin)[0]
		if valid_idx.size == 0:
			return 0.0, 0.0, fs_eff
		# 找局部峰
		peaks = []
		for k in valid_idx:
			if 0 < k < mag.size - 1 and mag[k] >= mag[k - 1] and mag[k] >= mag[k + 1]:
				peaks.append((float(mag[k]), int(k)))
		if not peaks:
			# 退化：取最大值
			k_max = int(valid_idx[np.argmax(mag[valid_idx])])
			peaks = [(float(mag[k_max]), k_max)]
		peaks.sort(reverse=True)
		sel = peaks[: max(1, int(self.n_modes))]
		omegas = []
		for _, k in sel:
			if 0 < k < mag.size - 1:
				denom = mag[k - 1] - 2.0 * mag[k] + mag[k + 1]
				delta = 0.5 * (mag[k - 1] - mag[k + 1]) / denom if denom != 0 else 0.0
			else:
				delta = 0.0
			f_k = float(freqs[k]) + float(delta) * (float(freqs[1]) - float(freqs[0]))
			f_k = max(f_k, fmin)
			omegas.append(2.0 * np.pi * f_k)
		# LSQ
		t_rel = tu - tu[0]
		cols = []
		for w in omegas:
			cols.append(np.cos(w * t_rel))
			cols.append(np.sin(w * t_rel))
		M = np.column_stack(cols)
		coeffs, *_ = np.linalg.lstsq(M, au, rcond=None)
		# 解析评估 η_now = Σ_k (-a_k/ω²) cos(ω_k t_now) + (-b_k/ω²) sin(ω_k t_now)
		t_now = float(t_rel[-1])
		heave_imu = 0.0
		for i, w in enumerate(omegas):
			ai = float(coeffs[2 * i])
			bi = float(coeffs[2 * i + 1])
			heave_imu += (-ai / (w * w)) * np.cos(w * t_now) + (-bi / (w * w)) * np.sin(w * t_now)
		heave_imu = float(heave_imu)
		# 杠杆臂修正：优先使用 ROS tf2 给出的刚体变换结果
		if lever_heave_m is not None and np.isfinite(lever_heave_m):
			lever = float(lever_heave_m)
		else:
			pitch_r, roll_r = self._buf_pr[-1]
			lever = lever_arm_heave_m(pitch_r, roll_r, self.lever_arm_m)
		heave_lidar = heave_imu + lever
		return heave_imu, heave_lidar, fs_eff

	def lever_arm_only(self, pitch_rad: float, roll_rad: float) -> float:
		"""不依赖加速度的仅杠杆臂分量（向后兼容旧 `bow_distance_m * sin(pitch)`）。"""
		return lever_arm_heave_m(pitch_rad, roll_rad, self.lever_arm_m)
