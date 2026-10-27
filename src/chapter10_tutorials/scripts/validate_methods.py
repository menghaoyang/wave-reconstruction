"""离线验证三项改进方法：

实验 1：csv_sync_slop_fft 的 hold-last 策略对 dir_deg / fft_period_s NaN 率的影响
实验 2：梯度结构张量(PCA)方向估计在合成数据上的精度 vs 2D-FFT 主峰
实验 3：ImuHeaveEstimator 在合成 IMU 数据上的位移恢复精度

运行：python3 validate_methods.py
"""

import csv
import os
import sys
import math
import time
import statistics
import numpy as np

REPO_SRC = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src")
sys.path.insert(0, REPO_SRC)
from wave_reconstruction_imu_heave import ImuHeaveEstimator
from wave_reconstruction_method_fft import _gradient_pca_direction


CSV_MAIN = "/home/ouc/wave_data/wave_reconstruction_metrics.csv"
CSV_DETAIL = "/home/ouc/wave_data/wave_reconstruction_metrics_detail.csv"


# ============================================================================
# 实验 1：csv_sync_slop_fft hold-last 模拟
# ============================================================================
def exp1_hold_last(window_minutes: float = 60.0):
	"""读取主 CSV 最近 window_minutes 分钟，模拟不同 slop_fft 下的 dir_deg NaN%。

	现有 CSV 中 dir_deg 已经因 slop=0.5s 早写为 NaN，无法精确还原原始 last_fft 时序。
	折中方案：把 NaN 看作"该帧无新 FFT"，NaN 段连续运行长度 ≤ slop_fft 时算作 hold-last 命中。
	"""
	with open(CSV_MAIN) as f:
		r = csv.reader(f); hdr = next(r); rows = list(r)
	t_end = float(rows[-1][0])
	t_start = t_end - window_minutes * 60.0
	sub = [row for row in rows if float(row[0]) >= t_start]
	hi = {n: i for i, n in enumerate(hdr)}

	ts = np.array([float(r[hi["timestamp_sec"]]) for r in sub])
	dirs = np.array([float(r[hi["dir_deg"]]) if r[hi["dir_deg"]] not in ("", "nan", "NaN") else np.nan for r in sub])
	N = len(sub)

	# 找到每帧"距离最近一次有效 dir 的时间差 dt_last"
	last_t = -np.inf
	last_v = np.nan
	dt_last = np.full(N, np.inf)
	last_val = np.full(N, np.nan)
	for i in range(N):
		if np.isfinite(dirs[i]):
			last_t = ts[i]; last_v = dirs[i]
		dt_last[i] = ts[i] - last_t if np.isfinite(last_t) else np.inf
		last_val[i] = last_v

	print(f"\n[EXP1] CSV 最近 {window_minutes:.0f} min, 共 {N} 行")
	print(f"  原始 dir_deg NaN% (slop_fft=0.5s等价): {100*np.mean(~np.isfinite(dirs)):.1f}%")
	print(f"  {'slop_fft(s)':<14}{'NaN%':<10}{'命中保持%':<14}{'平均hold龄(s)':<14}")
	for slop in (0.5, 1.0, 2.0, 3.0, 5.0, 8.0, 10.0, 15.0, 30.0):
		mask = (np.isfinite(last_val) & (dt_last <= slop))
		nan_pct = 100.0 * (1.0 - np.mean(mask))
		hold_pct = 100.0 * np.mean(mask & ~np.isfinite(dirs))  # 通过 hold 救回的比例
		hold_ages = dt_last[mask]
		mean_age = float(np.mean(hold_ages)) if hold_ages.size else 0.0
		print(f"  {slop:<14.1f}{nan_pct:<10.1f}{hold_pct:<14.1f}{mean_age:<14.3f}")


# ============================================================================
# 实验 2：梯度PCA vs 2D-FFT 在合成场上的方向精度
# ============================================================================
def synth_wave_grid(res: int, dx: float, theta_deg: float, k_cpm: float,
                    amp: float = 1.0, snr_db: float = 20.0,
                    fill: float = 1.0, seed: int = 0) -> np.ndarray:
	"""合成一个 res×res 的方向波场 + 高斯噪声 + 随机 hole（模拟低 fill_ratio）。"""
	rng = np.random.default_rng(seed)
	x = np.arange(res) * dx
	y = np.arange(res) * dx
	X, Y = np.meshgrid(x, y, indexing="ij")
	th = np.deg2rad(theta_deg)
	kx = k_cpm * np.cos(th); ky = k_cpm * np.sin(th)
	z = amp * np.cos(2 * np.pi * (kx * X + ky * Y))
	# 噪声
	sig_pow = float(np.mean(z ** 2))
	noise_pow = sig_pow / (10.0 ** (snr_db / 10.0))
	z = z + rng.normal(0.0, np.sqrt(noise_pow), size=z.shape)
	# 模拟 hole（fill<1.0 时把部分格变 0 模拟空格）
	if fill < 1.0:
		mask = rng.random(z.shape) < (1.0 - fill)
		z[mask] = 0.0
	return z, dx


def fft_peak_direction(z: np.ndarray, dx: float, dy: float,
                       cutoff_ratio: float = 0.2,
                       k_min_ratio: float = 0.02,
                       k_max_ratio: float = 0.2) -> tuple:
	"""复刻 wave_reconstruction_method_fft.py 的 2D-FFT 主峰方向估计。"""
	res = z.shape[0]
	z0 = z - float(np.mean(z))
	F = np.fft.fftshift(np.fft.fft2(z0))
	freqs_x = np.fft.fftshift(np.fft.fftfreq(res, d=dx))
	freqs_y = np.fft.fftshift(np.fft.fftfreq(res, d=dy))
	kx, ky = np.meshgrid(freqs_x, freqs_y, indexing="ij")
	k_mag = np.sqrt(kx ** 2 + ky ** 2)
	# 高斯低通
	nyq = min(0.5 / dx, 0.5 / dy)
	sigma = max(cutoff_ratio * nyq, 1e-6) / np.sqrt(2.0)
	lp = np.exp(-(k_mag ** 2) / (2.0 * sigma ** 2))
	F_lp = F * lp
	spec = np.abs(F)
	spec[k_mag < 1e-6] = 0.0
	peak_spec = np.abs(F_lp)
	k_min = k_min_ratio * nyq
	k_max = k_max_ratio * nyq
	mask = (k_mag >= k_min) & (k_mag <= k_max)
	peak_spec = np.where(mask, peak_spec, 0.0)
	if np.all(peak_spec == 0):
		return float("nan"), 0.0
	idx = np.unravel_index(np.argmax(peak_spec), peak_spec.shape)
	pk_x = float(kx[idx]); pk_y = float(ky[idx])
	dir_deg = (np.degrees(np.arctan2(pk_y, pk_x)) + 360.0) % 360.0
	return dir_deg, float(np.hypot(pk_x, pk_y))


def angle_err(a: float, b: float) -> float:
	"""方向上的最小误差（考虑 180° 周期，因为 sinusoidal 场方向有 180° 模糊）。"""
	if not (np.isfinite(a) and np.isfinite(b)):
		return float("nan")
	d = (a - b) % 360.0
	d = min(d, 360.0 - d)
	d = min(d, abs(d - 180.0))
	return d


def exp2_direction(n_trials: int = 50):
	rng = np.random.default_rng(42)
	scenarios = [
		("理想",    {"snr_db": 30, "fill": 1.0,  "res": 128}),
		("中等噪声", {"snr_db": 15, "fill": 1.0,  "res": 128}),
		("低fill",  {"snr_db": 20, "fill": 0.27, "res": 128}),
		("低fill+噪", {"snr_db": 10, "fill": 0.27, "res": 128}),
		("低分辨率", {"snr_db": 15, "fill": 0.30, "res": 64}),
		("极低fill", {"snr_db": 15, "fill": 0.15, "res": 128}),
	]
	print("\n[EXP2] 方向估计：2D-FFT 主峰 vs 梯度PCA")
	print(f"  {'场景':<14}{'方法':<10}{'NaN%':<8}{'有效误差中位(°)':<18}{'95%(°)':<10}{'平均时长(ms)':<14}")
	for name, params in scenarios:
		errs_fft = []; errs_pca = []
		nan_fft = nan_pca = 0
		t_fft = 0.0; t_pca = 0.0
		for trial in range(n_trials):
			theta = float(rng.uniform(0.0, 360.0))
			# 实际海况波长 30~80m -> k=0.0125~0.033 cpm
			k_cpm = float(rng.uniform(0.012, 0.05))
			# 网格 dx 根据 res 调整：FFT 模块用自适应 bbox，假设 200m × 200m
			dx = 200.0 / params["res"]
			z, _ = synth_wave_grid(params["res"], dx, theta, k_cpm,
			                       snr_db=params["snr_db"], fill=params["fill"], seed=trial)
			t0 = time.perf_counter()
			d_fft, k_fft = fft_peak_direction(z, dx, dx)
			t_fft += (time.perf_counter() - t0)
			t0 = time.perf_counter()
			d_pca, k_pca, conf = _gradient_pca_direction(z, dx, dx)
			t_pca += (time.perf_counter() - t0)
			# 置信度阈值
			if not np.isfinite(d_pca) or conf < 0.02:
				d_pca = float("nan")
			if np.isfinite(d_fft):
				errs_fft.append(angle_err(d_fft, theta))
			else:
				nan_fft += 1
			if np.isfinite(d_pca):
				errs_pca.append(angle_err(d_pca, theta))
			else:
				nan_pca += 1
		def stat(es, nn):
			if not es:
				return "—", "—"
			return f"{statistics.median(es):.2f}", f"{np.percentile(es, 95):.2f}"
		m_f, p_f = stat(errs_fft, nan_fft)
		m_p, p_p = stat(errs_pca, nan_pca)
		print(f"  {name:<14}{'FFT':<10}{100*nan_fft/n_trials:<8.1f}{m_f:<18}{p_f:<10}{1000*t_fft/n_trials:<14.2f}")
		print(f"  {'':<14}{'PCA':<10}{100*nan_pca/n_trials:<8.1f}{m_p:<18}{p_p:<10}{1000*t_pca/n_trials:<14.2f}")


# ============================================================================
# 实验 3：ImuHeaveEstimator 在合成 IMU 数据上的精度
# ============================================================================
def exp3_imu_heave():
	"""合成已知海浪 η(t) 与对应 a_z(t)，验证估计器恢复精度。"""
	print("\n[EXP3] ImuHeaveEstimator 合成验证")
	# 场景：A=1m, T=6s, 200Hz IMU, 30s 时序
	scenarios = [
		("A=1m T=6s 单频", dict(periods=[6.0], amps=[1.0], noise_az=0.05, drift=0.0)),
		("A=2m T=8s 单频", dict(periods=[8.0], amps=[2.0], noise_az=0.05, drift=0.0)),
		("双频组合",        dict(periods=[6.0, 10.0], amps=[1.0, 0.5], noise_az=0.05, drift=0.0)),
		("强噪声",          dict(periods=[6.0], amps=[1.0], noise_az=0.5,  drift=0.0)),
		("有零偏漂移",      dict(periods=[6.0], amps=[1.0], noise_az=0.05, drift=0.1)),
	]
	print(f"  {'场景':<22}{'fs(Hz)':<10}{'σ_eta_true':<14}{'σ_eta_est':<14}{'RMSE(m)':<12}{'相关r':<10}")
	for name, p in scenarios:
		fs = 200.0
		duration = 60.0
		t = np.arange(0, duration, 1.0 / fs)
		eta = np.zeros_like(t)
		az = np.zeros_like(t)
		for T, A in zip(p["periods"], p["amps"]):
			w = 2 * np.pi / T
			eta += A * np.sin(w * t)
			az += -A * w * w * np.sin(w * t)  # d²η/dt²
		# IMU 测量值：扣除重力前包含 g
		az_meas = az + 9.81  # 假设船在水平位
		# 噪声 + 漂移
		rng = np.random.default_rng(0)
		az_meas = az_meas + rng.normal(0.0, p["noise_az"], size=t.shape) + p["drift"]
		# 推入估计器
		est = ImuHeaveEstimator(window_sec=12.0, highpass_hz=0.05,
		                       lever_arm_m=(0.0, 0.0, 0.0))  # 无杠杆
		eta_est = np.full_like(t, np.nan)
		for i in range(len(t)):
			est.push(float(t[i]), float(az_meas[i]), 0.0, 0.0)
			# 每秒输出一次，但要使估计与"当前帧"对应
			if i > int(fs * 24.5) and i % int(fs / 5) == 0:  # warmup 24s 后开始, 5Hz 输出
				e_imu, e_bow, fs_eff = est.estimate()
				eta_est[i] = e_imu
		mask = np.isfinite(eta_est)
		if not np.any(mask):
			print(f"  {name:<22}{'—':<10}{'—':<14}{'—':<14}{'—':<12}{'—':<10}")
			continue
		eta_true_at = eta[mask]
		eta_est_at = eta_est[mask]
		rmse = float(np.sqrt(np.mean((eta_est_at - eta_true_at) ** 2)))
		corr = float(np.corrcoef(eta_est_at, eta_true_at)[0, 1]) if len(eta_est_at) > 1 else float("nan")
		print(f"  {name:<22}{fs:<10.0f}{np.std(eta_true_at):<14.3f}{np.std(eta_est_at):<14.3f}{rmse:<12.3f}{corr:<10.3f}")


if __name__ == "__main__":
	exp1_hold_last(window_minutes=60.0)
	exp2_direction(n_trials=50)
	exp3_imu_heave()
