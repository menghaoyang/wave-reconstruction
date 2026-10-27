"""IMU 垂荡（heave）估计模块。

用途：在已知 IMU(船尾驾驶室) 的线加速度时序基础上，估计 IMU 安装点的瞬时垂向位移
(heave)，并通过姿态(pitch/roll) + 杠杆臂修正得到船艏激光雷达处的垂荡。

数学原理：
  对 a_z(t) = d²η/dt² 做去重力 + 高通(去常数偏置/低频漂移) + 频域两次积分：
    η(ω) = -A_z(ω) / ω²   (ω≠0；用 H(ω)= -1/ω² 替代时域 ∫∫)
  实际实现采用滚动 FFT 滑窗 + 巴特沃斯高通(>0.05 Hz)。

刚体杠杆臂修正(船尾→船艏)：
  设车体坐标系 x 沿艏向，IMU 装于船尾，激光雷达装于船艏；
  从 IMU 到 LiDAR 的位移向量在体坐标系下记为 r = (L_x, L_y, L_z)。
  小角度近似下，IMU 处一点的体坐标系到地面坐标系的瞬时变换为：
      η_lidar ≈ η_imu + L_x * sin(pitch) + L_y * (-sin(roll))
  正 pitch(艏抬头)使艏部上升 → 与 LiDAR 几何垂荡同号。

注意：
  - IMU 装于船尾驾驶室时，仅靠 sin(pitch)*L 求"艏部位移相对船尾"的差，并未把
    船体整体上下浮沉(global heave)算进来；本模块通过对 a_z 做积分补回该全局分量。
  - 与原代码 `bow_distance_m * sin(pitch)` 的差别：本模块同时包含
    (a) 全局垂荡 η_imu（来自 a_z 积分）和
    (b) 杠杆臂 L * sin(pitch)（来自姿态）。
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


class ImuHeaveEstimator:
	"""频域两次积分估计垂荡，并用姿态杠杆臂得到船艏点位移。

	参数：
	  fs                : IMU 采样率 (Hz)，仅用于初始化默认窗口大小；运行期会用实际时间戳覆盖。
	  window_sec        : FFT 滑窗长度（秒），建议 8~16s（≥最大波周期的 2 倍）。
	  highpass_hz       : 高通截止 (Hz)，建议 0.04~0.06（去除 IMU 漂移与潮位长周期）。
	  gravity           : 当地重力加速度 (m/s²)。
	  remove_gravity    : True 时按当前姿态 (roll, pitch) 投影后扣除 g 分量。
	  lever_arm_m       : (L_x, L_y, L_z)，IMU 到 LiDAR 的体坐标位移；
	                      x 轴沿艏向、y 沿左舷、z 沿艉上方向。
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

	def estimate(self) -> Tuple[float, float, float]:
		"""返回 (heave_imu_m, heave_bow_m, fs_eff_hz)。

		heave_imu_m : IMU 安装点（船尾）的瞬时垂向位移（m），围绕 0 振荡
		heave_bow_m : 经杠杆臂修正后船艏 LiDAR 处的瞬时垂向位移（m）
		fs_eff_hz   : 实际有效采样率（用于诊断）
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
		# 杠杆臂修正：使用最近一次姿态
		pitch_r, roll_r = self._buf_pr[-1]
		Lx, Ly, _Lz = self.lever_arm_m
		heave_bow = heave_imu + Lx * float(np.sin(pitch_r)) + Ly * float(-np.sin(roll_r))
		return heave_imu, heave_bow, fs_eff

	def lever_arm_only(self, pitch_rad: float, roll_rad: float) -> float:
		"""不依赖加速度的仅杠杆臂分量（向后兼容旧 `bow_distance_m * sin(pitch)`）。"""
		Lx, Ly, _Lz = self.lever_arm_m
		return float(Lx * np.sin(pitch_rad) + Ly * (-np.sin(roll_rad)))
