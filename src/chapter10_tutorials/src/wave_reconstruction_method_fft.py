"""FFT 重构与波要素估计模块。

提供网格化、低通滤波、方向谱与波高/周期估计等核心计算。
"""

from typing import Deque, Optional, Tuple

import numpy as np

import wave_reconstruction_method_grid as method_grid
import wave_reconstruction_method_mls as method_mls
import wave_reconstruction_method_poisson as method_poisson
import wave_reconstruction_method_neural as method_neural
import wave_reconstruction_method_spec_ls as method_spec_ls

from wave_reconstruction_grid import edges_from_centers, grid_with_dynamic_bounds


def _gradient_structure_tensor(grid_lp: np.ndarray, dx: float, dy: float) -> Optional[Tuple[float, float, float, int]]:
	"""带空洞保护的梯度结构张量：返回 (Sxx, Sxy, Syy, n_valid) 或 None。"""
	if grid_lp is None or grid_lp.size < 16 or dx <= 0.0 or dy <= 0.0:
		return None
	z = grid_lp.astype(np.float64)
	# 有效格点：非零 & 有限（栅格化时空洞填 0）
	valid = np.isfinite(z) & (np.abs(z) > 1e-12)
	if valid.sum() < max(16, int(0.05 * z.size)):
		return None
	# 用 NaN 标记无效像素，让中心差分自动产生 NaN（任一侧无效则梯度无效）
	zn = np.where(valid, z, np.nan)
	gx = np.full_like(zn, np.nan)
	gy = np.full_like(zn, np.nan)
	# x 方向（axis=0）
	cen_x = np.zeros_like(valid)
	cen_x[1:-1, :] = valid[1:-1, :] & valid[2:, :] & valid[:-2, :]
	fwd_x = np.zeros_like(valid)
	fwd_x[:-1, :] = valid[:-1, :] & valid[1:, :]
	bwd_x = np.zeros_like(valid)
	bwd_x[1:, :] = valid[1:, :] & valid[:-1, :]
	gx_cen = np.full_like(zn, np.nan)
	gx_cen[1:-1, :] = (zn[2:, :] - zn[:-2, :]) / (2.0 * dx)
	gx_fwd = np.full_like(zn, np.nan)
	gx_fwd[:-1, :] = (zn[1:, :] - zn[:-1, :]) / dx
	gx_bwd = np.full_like(zn, np.nan)
	gx_bwd[1:, :] = (zn[1:, :] - zn[:-1, :]) / dx
	gx = np.where(cen_x, gx_cen, gx)
	gx = np.where(np.isnan(gx) & fwd_x, gx_fwd, gx)
	gx = np.where(np.isnan(gx) & bwd_x, gx_bwd, gx)
	# y 方向（axis=1）
	cen_y = np.zeros_like(valid)
	cen_y[:, 1:-1] = valid[:, 1:-1] & valid[:, 2:] & valid[:, :-2]
	fwd_y = np.zeros_like(valid)
	fwd_y[:, :-1] = valid[:, :-1] & valid[:, 1:]
	bwd_y = np.zeros_like(valid)
	bwd_y[:, 1:] = valid[:, 1:] & valid[:, :-1]
	gy_cen = np.full_like(zn, np.nan)
	gy_cen[:, 1:-1] = (zn[:, 2:] - zn[:, :-2]) / (2.0 * dy)
	gy_fwd = np.full_like(zn, np.nan)
	gy_fwd[:, :-1] = (zn[:, 1:] - zn[:, :-1]) / dy
	gy_bwd = np.full_like(zn, np.nan)
	gy_bwd[:, 1:] = (zn[:, 1:] - zn[:, :-1]) / dy
	gy = np.where(cen_y, gy_cen, gy)
	gy = np.where(np.isnan(gy) & fwd_y, gy_fwd, gy)
	gy = np.where(np.isnan(gy) & bwd_y, gy_bwd, gy)
	# 仅取中心有效 & gx,gy 都有限的像素
	mask = valid & np.isfinite(gx) & np.isfinite(gy)
	if mask.sum() < 16:
		return None
	gxv = gx[mask]; gyv = gy[mask]
	sxx = float(np.sum(gxv * gxv))
	syy = float(np.sum(gyv * gyv))
	sxy = float(np.sum(gxv * gyv))
	return sxx, sxy, syy, int(gxv.size)


def _gradient_pca_direction(grid_lp: np.ndarray, dx: float, dy: float) -> Tuple[float, float, float]:
	"""基于空间梯度结构张量(PCA)的方向估计——2D-FFT 主峰失败时的兜底方法。

	返回 (peak_dir_deg, peak_k_cpm_estimate, confidence)；
	confidence ∈ [0,1] 为各向异性 (λmax-λmin)/(λmax+λmin)。
	"""
	tensor = _gradient_structure_tensor(grid_lp, dx, dy)
	if tensor is None:
		return float("nan"), 0.0, 0.0
	sxx, syy, sxy, n_valid = tensor
	if n_valid < 16:
		return float("nan"), 0.0, 0.0
	tr = sxx + syy
	det = sxx * syy - sxy * sxy
	disc = max(0.0, tr * tr / 4.0 - det)
	lam_max = tr / 2.0 + np.sqrt(disc)
	lam_min = tr / 2.0 - np.sqrt(disc)
	if abs(sxy) > 1e-12:
		vx = lam_max - syy
		vy = sxy
	else:
		vx, vy = (1.0, 0.0) if sxx >= syy else (0.0, 1.0)
	deg = (float(np.degrees(np.arctan2(vy, vx))) + 360.0) % 360.0
	conf = float((lam_max - lam_min) / (lam_max + lam_min + 1e-12))
	# k 估计：|∇z|≈k·|z| → k ≈ rms(|∇z|) / rms(|z|)
	rms_grad = float(np.sqrt(tr / max(1, n_valid)))
	z = grid_lp.astype(np.float64)
	valid = np.isfinite(z) & (np.abs(z) > 1e-12)
	z_in_mask = z[valid]
	rms_z = float(np.sqrt(np.mean(z_in_mask ** 2))) if z_in_mask.size else 0.0
	if rms_z > 1e-9:
		k_est_rad = rms_grad / rms_z
		k_est_cpm = k_est_rad / (2.0 * np.pi)
	else:
		k_est_cpm = 0.0
	return deg, float(k_est_cpm), conf



def _compute_wave_height_raw(
	grid: np.ndarray,
	x_centers: np.ndarray,
	y_centers: np.ndarray,
	clip_low: float,
	clip_high: float,
	detrend: bool,
) -> float:
	"""计算单帧波高（4σ），包含去趋势与分位裁剪。"""
	z = grid
	mask = np.isfinite(z)
	if not mask.any():
		return float("nan")
	z_vals = z[mask]
	# 去趋势：拟合平面 ax+by+c
	if detrend:
		xg, yg = np.meshgrid(x_centers, y_centers, indexing="ij")
		xv = xg[mask]
		yv = yg[mask]
		A = np.stack((xv, yv, np.ones_like(xv)), axis=1)
		coef, _, _, _ = np.linalg.lstsq(A, z_vals, rcond=None)
		a, b, c = coef
		z_plane = a * xg + b * yg + c
		z = z - z_plane
		z_vals = z[mask]
	# 百分位裁剪
	low = np.percentile(z_vals, clip_low)
	high = np.percentile(z_vals, clip_high)
	if high - low < 1e-6:
		low = low - 1e-6
		high = high + 1e-6
	z_clipped = np.clip(z_vals, low, high)
	std_z = float(np.std(z_clipped))
	return 4.0 * std_z


def analyze_wave(
	points: np.ndarray,
	grid_res: int,
	adaptive_grid: bool,
	adaptive_min_fill: float,
	adaptive_min_mean: float,
	adaptive_min_res: int,
	adaptive_bbox: bool,
	adaptive_bbox_low_quantiles,
	adaptive_bbox_min_coverage: float,
	adaptive_bbox_debug: bool,
	min_bbox_area: float,
	cutoff: float,
	fft_filter: str,
	peak_use_lp: bool,
	peak_min_k_ratio: float,
	peak_max_k_ratio: float,
	peak_use_weighted: bool,
	peak_energy_ratio: float,
	clip_low: float,
	clip_high: float,
	detrend: bool,
	wave_height_source: str,
	wave_height_blend: float,
	height_history: Deque[float],
	height_filter: str,
	reconstruction_method: str = "fft",
	grid_gaussian_kernel: int = 7,
	grid_gaussian_sigma: float = 1.6,
	mls_radius: float = 1.5,
	mls_regularization: float = 1e-6,
	mls_batch_size: int = 4096,
	mls_poly_order: int = 2,
	mls_min_points: int = 12,
	spec_ls_regularization: float = 1e-6,
	spec_ls_max_points: int = 8000,
	spec_ls_k_batch_size: int = 64,
	spec_ls_top_components: int = 8,
	poisson_depth: int = 8,
	poisson_scale: float = 1.1,
	poisson_density_quantile: float = 0.05,
	poisson_normal_radius: float = 1.5,
	poisson_normal_nn: int = 20,
	poisson_ray_margin: float = 2.0,
	neural_hidden: int = 64,
	neural_layers: int = 2,
	neural_epochs: int = 60,
	neural_batch: int = 512,
	neural_lr: float = 1e-3,
	neural_l2: float = 1e-6,
	neural_train_points: int = 12000,
	compute_wave_params: bool = True,
	hs_reference: float = float("nan"),
) -> Tuple[
	np.ndarray,
	np.ndarray,
	np.ndarray,
	np.ndarray,
	float,
	float,
	float,
	float,
	float,
	float,
	float,
	np.ndarray,
	np.ndarray,
	Tuple[int, float, float, float, int, int],
]:
	"""网格化高度→FFT 低通→方向、波高、周期估计，含自适应分辨率与统计。

	返回：
	- grid_lp: 低通重构面（零均值）
	- spectrum: 频谱幅值 |F|
	- kx, ky: 频率网格（cycles/m）
	- peak_dir_deg: 方向谱峰值角度（度）
	- wave_height: 4σ 波高估计
	- wave_height_spec: 由谱能量估计的 Hs
	- wave_period: 深水色散推得周期
	- peak_kx/ky: 峰值波数（cycles/m）
	- grid_mean: 原始网格均值（用于恢复绝对水位）
	- x_centers/y_centers: 网格中心坐标
	- stats: (res, fill_ratio, mean_count, area, total_points, used_points)
	"""
	x = points[:, 0]
	y = points[:, 1]
	z = points[:, 2]

	res_work = int(grid_res)
	grid = None
	x_centers = None
	y_centers = None
	counts = None
	area = 0.0
	fill_ratio = 0.0
	mean_count = 0.0
	used_points = 0
	while True:
		# 先按当前分辨率栅格化，并统计填充率与每格平均点数
		grid, x_centers, y_centers, counts, area = grid_with_dynamic_bounds(
			x,
			y,
			z,
			res_work,
			adaptive_bbox=adaptive_bbox,
			adaptive_bbox_low_quantiles=adaptive_bbox_low_quantiles,
			adaptive_bbox_min_coverage=adaptive_bbox_min_coverage,
			min_bbox_area=min_bbox_area,
			adaptive_bbox_debug=adaptive_bbox_debug,
		)
		total_cells = counts.size
		filled = counts > 0
		filled_cells = int(np.count_nonzero(filled))
		fill_ratio = float(filled_cells) / float(total_cells) if total_cells > 0 else 0.0
		used_points = int(np.sum(counts))
		mean_count = float(np.mean(counts[filled])) if filled_cells > 0 else 0.0
		# 若开启自适应网格：填充率或均值不足时降低分辨率，直到达到阈值或触达最小分辨率
		if not adaptive_grid:
			break
		if (fill_ratio >= adaptive_min_fill and mean_count >= adaptive_min_mean) or res_work <= adaptive_min_res:
			break
		res_work = max(int(adaptive_min_res), res_work // 2)

	# FFT 只需要零均值输入；空洞应对齐当前水位均值，避免 0.0 填充引入大尺度偏置。
	grid_raw = np.array(grid, copy=True)
	grid_mean = float(np.nanmean(grid_raw)) if np.isfinite(np.nanmean(grid_raw)) else 0.0
	grid_filled = np.where(np.isnan(grid_raw), grid_mean, grid_raw)
	grid_centered = grid_filled - grid_mean
	method = str(reconstruction_method).strip().lower()
	grid_recon_abs = None
	spec_ls_spectrum = None
	spec_ls_kx = None
	spec_ls_ky = None
	spec_ls_peak_kx = None
	spec_ls_peak_ky = None
	if method == "grid":
		grid_recon_abs = method_grid.reconstruct_surface(
			grid_raw,
			grid_gaussian_kernel,
			grid_gaussian_sigma,
		)
	elif method == "mls":
		grid_recon_abs = method_mls.reconstruct_surface(
			x,
			y,
			z,
			x_centers,
			y_centers,
			mls_radius,
			mls_regularization,
			mls_batch_size,
			mls_poly_order,
			mls_min_points,
		)
	elif method == "spec_ls":
		(
			grid_recon_abs,
			spec_ls_spectrum,
			spec_ls_kx,
			spec_ls_ky,
			spec_ls_peak_kx,
			spec_ls_peak_ky,
		) = method_spec_ls.reconstruct_surface_and_spectrum(
			x,
			y,
			z,
			x_centers,
			y_centers,
			cutoff,
			peak_min_k_ratio,
			peak_max_k_ratio,
			spec_ls_regularization,
			spec_ls_max_points,
			spec_ls_k_batch_size,
			spec_ls_top_components,
		)
	elif method == "poisson":
		try:
			grid_recon_abs = method_poisson.reconstruct_surface(
				x,
				y,
				z,
				x_centers,
				y_centers,
				poisson_depth,
				poisson_scale,
				poisson_density_quantile,
				poisson_normal_radius,
				poisson_normal_nn,
				poisson_ray_margin,
			)
		except Exception as exc:
			raise RuntimeError(f"Poisson reconstruction failed: {exc}") from exc
	elif method == "neural":
		grid_recon_abs = method_neural.reconstruct_surface(
			x,
			y,
			z,
			x_centers,
			y_centers,
			neural_train_points,
			neural_hidden,
			neural_layers,
			neural_epochs,
			neural_batch,
			neural_lr,
			neural_l2,
		)
	else:
		method = "fft"
		grid_recon_abs = grid_filled.astype(np.float32)

	# FFT 频域法默认对原始网格执行低通；其他方法直接对其重构面做谱分析
	if method == "fft":
		xfreq = np.fft.fftfreq(res_work, d=float(np.mean(np.diff(x_centers))) if x_centers.size > 1 else 1.0)
		yfreq = np.fft.fftfreq(res_work, d=float(np.mean(np.diff(y_centers))) if y_centers.size > 1 else 1.0)
		kx_raw, ky_raw = np.meshgrid(np.fft.fftshift(xfreq), np.fft.fftshift(yfreq), indexing="ij")
		k_mag_raw = np.sqrt(kx_raw ** 2 + ky_raw ** 2)
		nyquist_x = 0.5 / (float(np.mean(np.diff(x_centers))) if x_centers.size > 1 else 1.0)
		nyquist_y = 0.5 / (float(np.mean(np.diff(y_centers))) if y_centers.size > 1 else 1.0)
		nyquist = min(nyquist_x, nyquist_y)
		cutoff_hz = float(np.clip(cutoff, 0.01, 0.49)) * nyquist
		F_raw = np.fft.fftshift(np.fft.fft2(grid_centered))
		if str(fft_filter).lower() == "gaussian":
			sigma_hz = max(cutoff_hz, 1e-6) / np.sqrt(2.0)
			lp_mask = np.exp(-(k_mag_raw ** 2) / (2.0 * sigma_hz ** 2))
		else:
			lp_mask = (k_mag_raw <= cutoff_hz).astype(np.float32)
		F_lp = F_raw * lp_mask
		grid_lp = np.real(np.fft.ifft2(np.fft.ifftshift(F_lp))).astype(np.float32)
		grid_recon_abs = grid_lp + grid_mean
	else:
		grid_lp = (grid_recon_abs - float(np.mean(grid_recon_abs))).astype(np.float32)

	# 频域：构造对称频率网格，做 FFT 并计算波数幅度（带物理间距）
	dx = float(np.mean(np.diff(x_centers))) if x_centers.size > 1 else 1.0
	dy = float(np.mean(np.diff(y_centers))) if y_centers.size > 1 else 1.0
	F = np.fft.fftshift(np.fft.fft2(grid_lp))
	F_lp = F

	if method == "spec_ls" and spec_ls_spectrum is not None and spec_ls_kx is not None and spec_ls_ky is not None:
		spectrum = spec_ls_spectrum.astype(np.float32)
		kx = spec_ls_kx.astype(np.float32)
		ky = spec_ls_ky.astype(np.float32)
		if compute_wave_params:
			peak_kx = float(spec_ls_peak_kx) if spec_ls_peak_kx is not None else 0.0
			peak_ky = float(spec_ls_peak_ky) if spec_ls_peak_ky is not None else 0.0
			peak_k = float(np.hypot(peak_kx, peak_ky))
			if peak_k > 1e-9:
				peak_dir_rad = np.arctan2(peak_ky, peak_kx)
				peak_dir_deg = (np.degrees(peak_dir_rad) + 360.0) % 360.0
			else:
				peak_dir_deg = float("nan")
		else:
			peak_kx = float("nan")
			peak_ky = float("nan")
			peak_k = 0.0
			peak_dir_deg = float("nan")
	else:
		freqs_x = np.fft.fftshift(np.fft.fftfreq(res_work, d=dx))
		freqs_y = np.fft.fftshift(np.fft.fftfreq(res_work, d=dy))
		kx, ky = np.meshgrid(freqs_x, freqs_y, indexing="ij")
		k_mag = np.sqrt(kx ** 2 + ky ** 2)

		# 方向谱：幅值谱，去掉 DC
		spectrum = np.abs(F)
		spectrum[k_mag < 1e-6] = 0.0  # 去掉 DC
		if not compute_wave_params:
			peak_dir_deg = float("nan")
			peak_k = 0.0
			peak_kx = float("nan")
			peak_ky = float("nan")
		else:
			# 主峰搜索：可限定波数比例范围，降低噪声峰干扰
			peak_spec = np.abs(F_lp) if peak_use_lp else spectrum
			nyquist = min(0.5 / dx, 0.5 / dy)
			k_min = max(0.0, float(peak_min_k_ratio)) * nyquist
			k_max_ratio_eff = float(peak_max_k_ratio)
			if k_max_ratio_eff <= 0.0:
				k_max_ratio_eff = float(np.clip(cutoff, 0.01, 0.49))
			k_max = max(k_min + 1e-6, k_max_ratio_eff * nyquist)
			search_mask = (k_mag >= k_min) & (k_mag <= k_max)
			peak_spec = np.where(search_mask, peak_spec, 0.0)
			if np.all(peak_spec == 0):
				# 2D-FFT 主峰失效：使用空间梯度结构张量(PCA)兜底估计方向 + 周期
				gpc_dir, gpc_k, gpc_conf = _gradient_pca_direction(grid_lp, dx, dy)
				if np.isfinite(gpc_dir) and gpc_conf > 0.02 and gpc_k > 1e-9:
					peak_dir_deg = gpc_dir
					peak_k = gpc_k
					peak_dir_rad = np.deg2rad(gpc_dir)
					peak_kx = float(gpc_k * np.cos(peak_dir_rad))
					peak_ky = float(gpc_k * np.sin(peak_dir_rad))
				else:
					peak_dir_deg = float("nan")
					peak_k = 0.0
					peak_kx = 0.0
					peak_ky = 0.0
			else:
				idx = np.unravel_index(np.argmax(peak_spec), peak_spec.shape)
				peak_kx = float(kx[idx])
				peak_ky = float(ky[idx])
				peak_k = float(np.hypot(peak_kx, peak_ky))
				peak_dir_rad = np.arctan2(peak_ky, peak_kx)
				peak_dir_deg = (np.degrees(peak_dir_rad) + 360.0) % 360.0
				# 可选：用能量权重的质心替代单点峰值，增强稳定性
				use_weighted = bool(peak_use_weighted)
				thresh = float(peak_energy_ratio)
				if use_weighted and 0.0 < thresh < 1.0:
					peak_max = float(np.max(peak_spec))
					if peak_max > 0.0:
						mask = peak_spec >= (peak_max * thresh)
						weights = np.where(mask, peak_spec, 0.0)
						w_sum = float(np.sum(weights))
						if w_sum > 0.0:
							kx_w = float(np.sum(kx * weights) / w_sum)
							ky_w = float(np.sum(ky * weights) / w_sum)
							k_w = float(np.hypot(kx_w, ky_w))
							if k_w > 1e-9:
								peak_kx = kx_w
								peak_ky = ky_w
								peak_k = k_w
								peak_dir_rad = np.arctan2(peak_ky, peak_kx)
								peak_dir_deg = (np.degrees(peak_dir_rad) + 360.0) % 360.0

	if compute_wave_params:
		# 波高：4σ（可选去趋势与分位裁剪）
		h_lp = _compute_wave_height_raw(
			grid_lp,
			x_centers,
			y_centers,
			clip_low,
			clip_high,
			detrend,
		)
		h_raw = _compute_wave_height_raw(
			grid_recon_abs,
			x_centers,
			y_centers,
			clip_low,
			clip_high,
			detrend,
		)
		mode = str(wave_height_source).lower()
		if mode == "raw":
			height_raw = h_raw
		elif mode == "blend":
			w = min(1.0, max(0.0, float(wave_height_blend)))
			height_raw = (1.0 - w) * h_lp + w * h_raw
		else:
			height_raw = h_lp
		if np.isfinite(height_raw):
			height_raw = float(height_raw)
		# 滑动滤波
		height_history.append(height_raw)
		if height_filter.lower() == "mean":
			wave_height = float(np.mean(height_history))
		else:
			wave_height = float(np.median(height_history))
		# 谱能量估计 Hs (m0 = sum|F|^2 / N^2)
		if grid_lp.size > 0:
			power_sum = float(np.sum(np.abs(F_lp) ** 2))
			m0 = power_sum / float(grid_lp.size ** 2)
			wave_height_spec = 4.0 * float(np.sqrt(max(m0, 0.0)))
		else:
			wave_height_spec = float("nan")
		# 周期：深水色散 ω^2 = g k(rad/m)
		if peak_k > 1e-6:
			peak_k_rad = 2.0 * np.pi * peak_k  # cycles/m -> rad/m
			omega = np.sqrt(9.81 * peak_k_rad)
			wave_period = float(2.0 * np.pi / omega)
			# 物理合理性门限：2.5-20s；PCA 兜底可能输出非物理高 k（短周期），此处过滤
			if wave_period < 2.5 or wave_period > 20.0:
				wave_period = float("nan")
			# 域面积动态门限：依赖参考 Hs 推算所需最小域（JONSWAP λ≈63·Hs，需覆盖 1 个波长）
			# min_area = max(100, 1000·Hs²)；无参考 Hs 时退回静态 400m²
			if np.isfinite(hs_reference) and hs_reference > 0.0:
				_min_area = max(100.0, 1000.0 * float(hs_reference) ** 2)
			else:
				_min_area = 400.0
			if area < _min_area:
				wave_period = float("nan")
		else:
			wave_period = float("nan")
	else:
		wave_height = float("nan")
		wave_height_spec = float("nan")
		wave_period = float("nan")

	stats = (res_work, fill_ratio, mean_count, area, int(points.shape[0]), used_points)
	return (
		grid_lp,
		spectrum.astype(np.float32),
		kx.astype(np.float32),
		ky.astype(np.float32),
		peak_dir_deg,
		wave_height,
		wave_height_spec,
		wave_period,
		float(peak_kx),
		float(peak_ky),
		float(grid_mean),
		x_centers,
		y_centers,
		stats,
	)


def compute_reconstruction_error(
	points: np.ndarray,
	grid: np.ndarray,
	x_centers: np.ndarray,
	y_centers: np.ndarray,
) -> Tuple[float, float, float, int]:
	"""逐点与网格插值对比，返回 RMSE/MAE/Median-Abs 和有效点数。"""
	x = points[:, 0]
	y = points[:, 1]
	z = points[:, 2]
	if grid is None or grid.size == 0:
		return float("nan"), float("nan"), float("nan"), 0
	# 根据中心点推算边界，用 searchsorted 找到每个点所在的网格单元
	x_edges = edges_from_centers(x_centers)
	y_edges = edges_from_centers(y_centers)
	ix = np.searchsorted(x_edges, x, side="right") - 1
	iy = np.searchsorted(y_edges, y, side="right") - 1
	valid = (ix >= 0) & (iy >= 0) & (ix < len(x_centers) - 1) & (iy < len(y_centers) - 1)
	if not np.any(valid):
		return float("nan"), float("nan"), float("nan"), 0
	x = x[valid]
	y = y[valid]
	z = z[valid]
	ix = ix[valid]
	iy = iy[valid]
	# 双线性插值
	x0 = x_centers[ix]
	x1 = x_centers[ix + 1]
	y0 = y_centers[iy]
	y1 = y_centers[iy + 1]
	z00 = grid[ix, iy]
	z10 = grid[ix + 1, iy]
	z01 = grid[ix, iy + 1]
	z11 = grid[ix + 1, iy + 1]
	finite = np.isfinite(z00) & np.isfinite(z10) & np.isfinite(z01) & np.isfinite(z11)
	if not np.any(finite):
		return float("nan"), float("nan"), float("nan"), 0
	x = x[finite]
	y = y[finite]
	z = z[finite]
	x0 = x0[finite]
	x1 = x1[finite]
	y0 = y0[finite]
	y1 = y1[finite]
	z00 = z00[finite]
	z10 = z10[finite]
	z01 = z01[finite]
	z11 = z11[finite]
	# grid 是零均值低通表面：将点的 z 去掉自身均值，使残差对齐参考系
	z = z - float(np.mean(z))
	tx = (x - x0) / (x1 - x0 + 1e-12)
	ty = (y - y0) / (y1 - y0 + 1e-12)
	z_interp = (
		(1 - tx) * (1 - ty) * z00
		+ tx * (1 - ty) * z10
		+ (1 - tx) * ty * z01
		+ tx * ty * z11
	)
	res = z - z_interp
	rmse = float(np.sqrt(np.mean(res ** 2)))
	mae = float(np.mean(np.abs(res)))
	med = float(np.median(np.abs(res)))
	return rmse, mae, med, int(res.size)


def _gradient_structure_tensor_raw(
    px: np.ndarray,
    py: np.ndarray,
    pz: np.ndarray,
    radius: float = 1.5,
    min_nb: int = 1,  # R3.4：5→1（4 点帧点饥饿极限；原"每点≥5邻居"在 2×2 场必死）
    max_neighbors: int = 64,
    plane_subtract: bool = False,
) -> Optional[Tuple[float, float, float, int]]:
    """原始点云梯度结构张量（不插值网格，逐点邻域平面拟合）。

    背景：稀疏点云（~1 点/m²）栅格化到 128×128 分析网格时，>99% 格子为
    插值/填零虚构值，结构张量被填充模式钉死在网格轴（浪向输出恒 0~1°，
    R2.8/2.9/2.10 三轮浪向全部冻结）。本函数对每点取半径 radius 内邻居
    最小二乘拟合平面，梯度按邻居数加权累积。

    工程约束（Livox 单帧 2.4 万点，密度可达数百点/m²）：
      * 邻域分块计算，不构造 N×N 稠密矩阵（2.4 万点会直接 OOM，实测 9 GB）；
      * max_neighbors>0 时每点随机截断邻居数，把逐点 lstsq 代价钉在有界范围。

    返回 (Sxx, Sxy, Syy, n_grad) 或 None（有效梯度不足，阈值 16）。
    """
    px = np.asarray(px, dtype=np.float64)
    py = np.asarray(py, dtype=np.float64)
    pz = np.asarray(pz, dtype=np.float64)
    n = px.size
    if n < min_nb + 1 or radius <= 0.0:
        return None
    # R6.17：`plane_subtract` 提供逐帧去平面，但**默认关闭**——实测它在本系统
    # 的视场几何下会把真波梯度一起减掉：
    #   视场是 40 m（x）× 3 m（y）的**细长条**，θ_true=55° 时 Sxx 5.76→0.96、
    #   Sxy→−0.005，方向被推到 90.4°（真值 55°）。
    # 原因：λ≈300 m 的波面在 40 m 跨度上本身就近似一个平面，静态 x 倾斜与波面
    # x 梯度在整个窗口内**不可分**。要去掉静态倾斜必须用“逐格时间均值”那类
    # 时序信息（如 LSE 的做法），不能靠逐帧平面。
    # 保留开关供离线实验/其它几何使用。
    if plane_subtract and n >= 4:
        A = np.column_stack((np.ones(n), px, py))
        try:
            coef, *_ = np.linalg.lstsq(A, pz, rcond=None)
            pz = pz - A @ coef
        except Exception:
            pass
    r2 = radius * radius
    sxx = sxy = syy = 0.0
    n_grad = 0
    rng = np.random.default_rng(0)
    # 分块计算邻域：不再一次性构造 N×N 稠密矩阵。
    # Livox 单帧约 2.4 万点时，dx/dy 各需 4.6 GB，会直接触发 OOM（实测 9 GB）。
    block = max(1, int(2_000_000 // max(n, 1)))
    for start in range(0, n, block):
        stop = min(n, start + block)
        dx = px[start:stop, None] - px[None, :]
        dy = py[start:stop, None] - py[None, :]
        nb = (dx * dx + dy * dy) < r2
        idx = np.arange(start, stop)
        nb[np.arange(stop - start), idx] = False
        for local in range(stop - start):
            sel = nb[local]
            cnt = int(sel.sum())
            if cnt < min_nb:
                continue
            if max_neighbors > 0 and cnt > max_neighbors:
                cand = np.flatnonzero(sel)
                cand = rng.choice(cand, size=max_neighbors, replace=False)
                sel = np.zeros_like(sel)
                sel[cand] = True
            i = int(idx[local])
            X = px[sel] - px[i]
            Y = py[sel] - py[i]
            A = np.column_stack((X, Y, np.ones(X.size)))
            coef, *_ = np.linalg.lstsq(A, pz[sel], rcond=None)
            g0, g1 = float(coef[0]), float(coef[1])
            sxx += g0 * g0
            sxy += g0 * g1
            syy += g1 * g1
            n_grad += 1
    if n_grad < 1:  # R3.4：门 16→1（4 点帧允许；原 ≥16）
        return None
    return sxx, sxy, syy, n_grad
