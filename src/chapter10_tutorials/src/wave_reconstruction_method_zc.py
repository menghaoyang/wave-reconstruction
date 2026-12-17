"""零上跨法模块。

从代表性水位序列计算显著波高与谱峰周期，并发布结果。
"""

from collections import deque
from typing import Optional, Sequence, Tuple

import math

import numpy as np
from numpy.lib.stride_tricks import as_strided
try:
	from wave_reconstruction_method_probe_grid import build_probe_partition, assign_probe_boxes
except Exception:
	build_probe_partition = None
	assign_probe_boxes = None
from std_msgs.msg import Float32MultiArray, MultiArrayDimension

try:
    from wave_grid_boxes import BoxSeriesStore
except Exception:  # pragma: no cover
    BoxSeriesStore = None


def _as_tz_pair(item):
        """把单个探针序列统一成 (t_arr, z_arr)；无法解析返回 None。

        支持两种输入：
          ① 元素为 (t, z) 元组的序列（历史格式，内部转换）；
          ② (t_arr, z_arr) 两个 ndarray 的元组（调用方已预转换，直接复用）。
        R6.14：同一批探针数据在一轮里只转换一次，供多个口径共用。
        """
        if item is None:
                return None
        if (isinstance(item, tuple) and len(item) == 2
                        and isinstance(item[0], np.ndarray)
                        and isinstance(item[1], np.ndarray)):
                return item[0], item[1]
        try:
                return (np.array([p[0] for p in item], dtype=float),
                                np.array([p[1] for p in item], dtype=float))
        except (TypeError, IndexError, ValueError):
                return None


def resolve_grid_probe_sets(store, legacy_centers=None, max_boxes=0,
                            frozen_keys=None):
    """R5.11: 从固定栅格仓库解析本帧参与融合的探针集合。

    返回 ``(centers (n,2), probe_series [list[tuple]], degraded, keys)``。
    盒心由栅格几何决定、与当前帧点云无关，所以 ``centers`` 不会随帧漂移——
    这是“探针中心固定在网格中心”的落地实现。

    ``frozen_keys``：首次解析后固化的盒键列表。给定后不再按空帧率重新排序选盒，
    保证逐探针时间序列跨帧连续；否则每帧都可能换一批盒，历史序列被丢弃。
    ``legacy_centers`` 仅为兼容调用方签名而保留；store 存在时由栅格接管。
    """
    keys, degraded = store.fusion_set(max_boxes=int(max_boxes or 0),
                                      frozen_keys=frozen_keys)
    centers = store.centers(keys)
    series = [store.series(k) for k in keys]
    return centers, series, degraded, keys


def _quick_mean_period(t_arr, z_arr) -> float:
	"""粗估零上跨平均周期（秒），仅用于平滑窗守卫，故不做过零滤波。

	R6.13：``_resolve_smooth_window`` 需要先知道主周期才能判断中值窗是否会削峰。
	这里用**未滤波**序列直接做一次零上跨；带噪时结果偏小（多计伪跨），
	但守卫只关心数量级（是否超出 T/10），偏保守正是我们要的方向。
	"""
	try:
		z = np.asarray(z_arr, dtype=float)
		t = np.asarray(t_arr, dtype=float)
	except (TypeError, ValueError):
		return 0.0
	if z.size < 8 or t.size != z.size:
		return 0.0
	z = z - float(np.mean(z))
	dt_all = np.diff(t)
	up = (z[:-1] < 0.0) & (z[1:] >= 0.0) & (dt_all > 0.0)
	idx = np.flatnonzero(up)
	if idx.size < 3:
		return 0.0
	z_up = z[idx]
	z_next = z[idx + 1]
	alpha = (-z_up) / (z_next - z_up + 1e-12)
	cross = t[idx] + alpha * dt_all[idx]
	span = float(cross[-1] - cross[0])
	n_period = float(cross.size - 1)
	if n_period <= 0.0 or span <= 0.0:
		return 0.0
	period = span / n_period
	return period if np.isfinite(period) and period > 0.0 else 0.0


def _resolve_smooth_window(sample_dt: float, sample_window: int, width_sec: float,
						   period_sec: float = 0.0,
						   max_support_frac: float = 0.0) -> int:
	"""Resolve an odd sample count from a fixed physical support width.

	R6.13 新增周期守卫（默认关闭，需显式给 ``max_support_frac`` > 0）：
	滑动中值对正弦的削峰衰减约为 ``cos(pi * (win-1) * dt / T)``，其中
	``(win-1)*dt`` 是窗口的**全支撑宽度**（3 点窗 = 2*dt）。当采样过粗时
	该衰减会变成系统性低估：实测 h05L(Δt=0.706 s, Tp=8.03 s) 用 3 点中值
	让 ZC H1/3 低估 26%（复现脚本 tools/diag_zc_real_spectrum.py）。

	``max_support_frac`` 给出容忍度：要求 ``(win-1)*dt / T <= max_support_frac``，
	超出则把窗口逐 2 收缩（3→1→0），收缩到 1 即等同关闭中值。
	取 0.10 对应削峰抑制 ≤ 5%（cos(pi*0.10)=0.951）。
	``max_support_frac`` <= 0 或 ``period_sec`` 无效时保持旧行为。
	"""
	if not np.isfinite(sample_dt) or sample_dt <= 0.0:
		return max(0, int(sample_window))
	if width_sec > 0.0:
		window = max(1, int(round(float(width_sec) / float(sample_dt))) + 1)
	else:
		# 未给物理支撑宽度 ⇒ 沿用样本数配置（宽度为 0 不代表跳过守卫）
		window = max(1, int(sample_window))
	if window % 2 == 0:
		window += 1
	if (max_support_frac > 0.0 and np.isfinite(period_sec)
			and period_sec > 0.0 and window >= 3):
		max_support = float(max_support_frac) * float(period_sec)
		while window >= 3 and (window - 1) * float(sample_dt) > max_support:
			window -= 2
	return max(0, window)


def _interpolate_local_extreme(times, values, index: int, mode: str):
	"""Fit a parabola through three time-stamped samples around a local extremum."""
	if index <= 0 or index >= len(values) - 1 or len(times) != len(values):
		return float(times[index]), float(values[index])
	if mode not in ("min", "max"):
		return float(times[index]), float(values[index])
	x = np.asarray(times[index - 1:index + 2], dtype=float) - float(times[index])
	y = np.asarray(values[index - 1:index + 2], dtype=float)
	if not np.all(np.isfinite(x)) or not np.all(np.isfinite(y)) or np.any(np.diff(x) <= 0.0):
		return float(times[index]), float(values[index])
	a, b, c = np.polyfit(x, y, 2)
	if not np.isfinite(a) or abs(float(a)) <= 1e-12:
		return float(times[index]), float(values[index])
	if (mode == "max" and a >= 0.0) or (mode == "min" and a <= 0.0):
		return float(times[index]), float(values[index])
	vertex = -float(b) / (2.0 * float(a))
	if vertex < float(x[0]) or vertex > float(x[-1]):
		return float(times[index]), float(values[index])
	value = float(a) * vertex * vertex + float(b) * vertex + float(c)
	return float(times[index]) + vertex, value


def _refine_extremum_values(times, values, index_arr, mode: str) -> np.ndarray:
	"""向量化三点抛物线极值修正（与 ``_interpolate_local_extreme`` 等价）。

	三点唯一确定一条抛物线，故闭式顶点解与逐点 ``np.polyfit`` 结果相同；
	但把“每探针每帧 ~80 个波”的 Python 循环降到一次数组运算。
	这是 PARABOLA 能够作为生产默认的前提（旧实现 9 探针 × 每帧 >700 次 polyfit，
	是 r612 基线 58%~74% 丢帧的主要 CPU 来源之一）。
	"""
	values = np.asarray(values, dtype=float)
	t = np.asarray(times, dtype=float)
	out = values[np.asarray(index_arr, dtype=int)].astype(float)
	idx = np.asarray(index_arr, dtype=int)
	ok = (idx > 0) & (idx < values.size - 1)
	if not np.any(ok):
		return out
	pos = np.flatnonzero(ok)
	i = idx[ok]
	y0, y1, y2 = values[i - 1], values[i], values[i + 1]
	d1 = t[i] - t[i - 1]
	d2 = t[i + 1] - t[i]
	good = np.isfinite(y0) & np.isfinite(y1) & np.isfinite(y2) & (d1 > 0.0) & (d2 > 0.0)
	if not np.any(good):
		return out
	y0, y1, y2 = y0[good], y1[good], y2[good]
	d1, d2 = d1[good], d2[good]
	with np.errstate(divide="ignore", invalid="ignore"):
		a = ((y2 - y1) / d2 + (y0 - y1) / d1) / (d1 + d2)
		b = (y2 - y1) / d2 - a * d2
		sign_ok = (a < 0.0) if mode == "max" else (a > 0.0)
		vertex = -b / (2.0 * a)
		value = y1 - b * b / (4.0 * a)
	usable = sign_ok & np.isfinite(value) & (vertex >= -d1) & (vertex <= d2)
	if np.any(usable):
		out[pos[good][usable]] = value[usable]
	return out


def _first_index_per_group(mask, groups):
	"""每组（连续同值 groups）中第一个 True 的位置；向量化避免逐段 argmax。"""
	cand = np.flatnonzero(mask)
	if cand.size == 0:
		return cand
	gid = groups[cand]
	first = np.empty(gid.size, dtype=bool)
	first[0] = True
	first[1:] = gid[1:] != gid[:-1]
	return cand[first]


def _spectral_peak_candidates(
	freqs: np.ndarray,
	power: np.ndarray,
	band: np.ndarray,
) -> Sequence[dict]:
	"""提取频带内局部谱峰候选，并估计简单 prominence。"""
	if freqs is None or power is None or band is None:
		return []
	if freqs.size != power.size or power.size != band.size or freqs.size < 2:
		return []
	idx_band = np.flatnonzero(band)
	if idx_band.size <= 0:
		return []
	idx_lo = int(idx_band[0])
	idx_hi = int(idx_band[-1])
	candidates = []
	for idx in idx_band:
		if idx <= 0 or idx >= power.size - 1:
			continue
		p0 = float(power[idx])
		if (not np.isfinite(p0)) or p0 <= 0.0:
			continue
		if p0 < float(power[idx - 1]) or p0 < float(power[idx + 1]):
			continue
		f0 = float(freqs[idx])
		if f0 <= 0.0 or (not np.isfinite(f0)):
			continue
		left = max(idx_lo, idx - 2)
		right = min(idx_hi, idx + 2)
		neigh = []
		for j in range(left, right + 1):
			if j == idx:
				continue
			pj = float(power[j])
			if np.isfinite(pj):
				neigh.append(pj)
		base = float(np.mean(neigh)) if neigh else 0.0
		prominence = max(0.0, p0 - base)
		candidates.append(
			{
				"idx": int(idx),
				"freq": f0,
				"period": float(1.0 / f0),
				"power": p0,
				"prominence": float(prominence),
			}
		)
	if not candidates:
		idx = int(idx_band[np.argmax(power[idx_band])])
		p0 = float(power[idx])
		f0 = float(freqs[idx])
		if np.isfinite(p0) and p0 > 0.0 and np.isfinite(f0) and f0 > 0.0:
			candidates.append(
				{
					"idx": int(idx),
					"freq": f0,
					"period": float(1.0 / f0),
					"power": p0,
					"prominence": float(p0),
				}
			)
	candidates.sort(key=lambda item: float(item["power"]), reverse=True)
	return candidates


def _select_stable_peak_candidate(
	candidates: Sequence[dict],
	reference_period: Optional[float],
) -> Optional[dict]:
	"""在候选谱峰中优先选择与历史主峰连续且能量足够的候选。"""
	if candidates is None or len(candidates) <= 0:
		return None
	best_global = candidates[0]
	ref = float(reference_period) if reference_period is not None else float("nan")
	if (not np.isfinite(ref)) or ref <= 0.0:
		return best_global

	global_power = max(1e-12, float(best_global.get("power", 0.0)))
	global_prom = max(1e-12, float(best_global.get("prominence", 0.0)))
	best = best_global
	best_score = -np.inf
	for cand in candidates[:8]:
		cand_power = float(cand.get("power", 0.0))
		cand_prom = float(cand.get("prominence", 0.0))
		cand_period = float(cand.get("period", float("nan")))
		if (not np.isfinite(cand_power)) or cand_power <= 0.0:
			continue
		if (not np.isfinite(cand_period)) or cand_period <= 0.0:
			continue
		if cand_power < 0.18 * global_power:
			continue
		if cand_prom < 0.08 * global_prom:
			continue
		ratio = max(cand_period / ref, ref / cand_period)
		dist = abs(np.log(max(1e-12, ratio)))
		score = np.log(cand_power / global_power) - 1.30 * dist
		score += 0.15 * np.log((cand_prom + 1e-12) / global_prom)
		if score > best_score:
			best_score = score
			best = cand
	return best


def _spectral_peak_period(
	t_arr: np.ndarray,
	z_arr: np.ndarray,
	min_period: float,
	max_period: float,
) -> Optional[float]:
	"""从时间序列估计谱峰周期（Tp）。

	步骤：
	1) 用中位采样间隔构造近似等间隔时间轴并插值
	2) 对去均值序列加 Hann 窗并做 rFFT
	3) 在 [1/max_period, 1/min_period] 频带内取能量峰值频率
	"""
	if t_arr is None or z_arr is None:
		return None
	if t_arr.size < 8 or z_arr.size < 8:
		return None
	dt = np.diff(t_arr)
	dt = dt[np.isfinite(dt) & (dt > 0.0)]
	if dt.size == 0:
		return None
	dt_med = float(np.median(dt))
	if not np.isfinite(dt_med) or dt_med <= 0.0:
		return None

	t0 = float(t_arr[0])
	t1 = float(t_arr[-1])
	span = t1 - t0
	if not np.isfinite(span) or span <= dt_med * 4.0:
		return None

	n_uniform = int(np.floor(span / dt_med)) + 1
	n_uniform = max(n_uniform, 8)
	max_uniform = 20000
	if n_uniform > max_uniform:
		n_uniform = max_uniform
		dt_med = span / float(max_uniform - 1)
	if dt_med <= 0.0:
		return None

	t_uniform = t0 + np.arange(n_uniform, dtype=float) * dt_med
	z_uniform = np.interp(t_uniform, t_arr, z_arr)
	z_uniform = z_uniform - float(np.mean(z_uniform))
	if not np.isfinite(z_uniform).any():
		return None
	if float(np.std(z_uniform)) <= 1e-12:
		return None

	if n_uniform >= 4:
		window = np.hanning(n_uniform)
	else:
		window = np.ones(n_uniform, dtype=float)
	spec = np.fft.rfft(z_uniform * window)
	freqs = np.fft.rfftfreq(n_uniform, d=dt_med)
	if freqs.size < 2:
		return None
	power = np.abs(spec) ** 2

	min_p = max(1e-6, float(min_period))
	max_p = max(min_p + 1e-6, float(max_period))
	f_low = 1.0 / max_p
	f_high = 1.0 / min_p
	# 物理频带硬门：不允许降级到无约束搜索，防止低频泄漏峰被误判为长周期波
	band = (freqs > 0.0) & (freqs >= f_low) & (freqs <= f_high)
	if not np.any(band):
		return None

	p = np.full_like(power, -np.inf, dtype=float)
	p[band] = power[band]
	idx = int(np.argmax(p))
	if (not np.isfinite(p[idx])) or p[idx] <= 0.0:
		return None
	f_peak = float(freqs[idx])
	if f_peak <= 0.0:
		return None
	return float(1.0 / f_peak)


def _resample_series_for_spectrum(
	t_arr: np.ndarray,
	z_arr: np.ndarray,
	t_uniform: np.ndarray,
) -> Optional[np.ndarray]:
	"""将单探针时间序列重采样到统一时间轴，并做去均值与 Hann 加窗。"""
	if t_arr is None or z_arr is None or t_uniform is None:
		return None
	if t_arr.size < 8 or z_arr.size < 8 or t_uniform.size < 8:
		return None
	z_uniform = np.interp(t_uniform, t_arr, z_arr)
	z_uniform = z_uniform - float(np.mean(z_uniform))
	if not np.isfinite(z_uniform).any():
		return None
	if float(np.std(z_uniform)) <= 1e-12:
		return None
	window = np.hanning(t_uniform.size) if t_uniform.size >= 4 else np.ones(t_uniform.size, dtype=float)
	return z_uniform * window


def _spectral_peak_period_multi(
	series_list: Sequence[Tuple[np.ndarray, np.ndarray]],
	min_period: float,
	max_period: float,
	reference_period: Optional[float] = None,
) -> Optional[float]:
	"""对多探针时间序列做统一重采样后平均功率谱，并取谱峰周期。"""
	if series_list is None or len(series_list) <= 0:
		return None
	t_starts = []
	t_ends = []
	dt_all = []
	valid_series = []
	for t_arr, z_arr in series_list:
		if t_arr is None or z_arr is None or t_arr.size < 8 or z_arr.size < 8:
			continue
		dt = np.diff(t_arr)
		dt = dt[np.isfinite(dt) & (dt > 0.0)]
		if dt.size == 0:
			continue
		valid_series.append((t_arr, z_arr))
		t_starts.append(float(t_arr[0]))
		t_ends.append(float(t_arr[-1]))
		dt_all.append(float(np.median(dt)))
	if len(valid_series) <= 0:
		return None

	t0 = max(t_starts)
	t1 = min(t_ends)
	if (not np.isfinite(t0)) or (not np.isfinite(t1)) or (t1 <= t0):
		return None
	dt_med = float(np.median(np.asarray(dt_all, dtype=float)))
	if (not np.isfinite(dt_med)) or dt_med <= 0.0:
		return None
	span = t1 - t0
	if span <= dt_med * 4.0:
		return None
	n_uniform = int(np.floor(span / dt_med)) + 1
	n_uniform = max(n_uniform, 8)
	max_uniform = 20000
	if n_uniform > max_uniform:
		n_uniform = max_uniform
		dt_med = span / float(max_uniform - 1)
	if dt_med <= 0.0:
		return None
	t_uniform = t0 + np.arange(n_uniform, dtype=float) * dt_med
	power_sum = None
	valid_count = 0
	for t_arr, z_arr in valid_series:
		arr = _resample_series_for_spectrum(t_arr, z_arr, t_uniform)
		if arr is None:
			continue
		spec = np.fft.rfft(arr)
		power = np.abs(spec) ** 2
		if power_sum is None:
			power_sum = power
		else:
			power_sum += power
		valid_count += 1
	if power_sum is None or valid_count <= 0:
		return None
	power_avg = power_sum / float(valid_count)
	freqs = np.fft.rfftfreq(n_uniform, d=dt_med)
	if freqs.size < 2:
		return None
	min_p = max(1e-6, float(min_period))
	max_p = max(min_p + 1e-6, float(max_period))
	f_low = 1.0 / max_p
	f_high = 1.0 / min_p
	# 物理频带硬门：不允许降级到无约束搜索
	band = (freqs > 0.0) & (freqs >= f_low) & (freqs <= f_high)
	if not np.any(band):
		return None
	candidates = _spectral_peak_candidates(freqs, power_avg, band)
	selected = _select_stable_peak_candidate(candidates, reference_period)
	if not selected:
		return None
	f_peak = float(selected.get("freq", float("nan")))
	if (not np.isfinite(f_peak)) or f_peak <= 0.0:
		return None
	return float(1.0 / f_peak)


def _spectral_hm0(
	t_arr: np.ndarray,
	z_arr: np.ndarray,
	min_period: float,
	max_period: float,
) -> Optional[float]:
	"""由一侧功率谱积分计算 Hm0（谱定义有义波高）。"""
	if t_arr is None or z_arr is None:
		return None
	if t_arr.size < 8 or z_arr.size < 8:
		return None
	dt = np.diff(t_arr)
	dt = dt[np.isfinite(dt) & (dt > 0.0)]
	if dt.size == 0:
		return None
	dt_med = float(np.median(dt))
	if not np.isfinite(dt_med) or dt_med <= 0.0:
		return None

	t0 = float(t_arr[0])
	t1 = float(t_arr[-1])
	span = t1 - t0
	if not np.isfinite(span) or span <= dt_med * 4.0:
		return None

	n_uniform = int(np.floor(span / dt_med)) + 1
	n_uniform = max(n_uniform, 8)
	max_uniform = 20000
	if n_uniform > max_uniform:
		n_uniform = max_uniform
		dt_med = span / float(max_uniform - 1)
	if dt_med <= 0.0:
		return None

	t_uniform = t0 + np.arange(n_uniform, dtype=float) * dt_med
	z_uniform = np.interp(t_uniform, t_arr, z_arr)
	z_uniform = z_uniform - float(np.mean(z_uniform))
	if not np.isfinite(z_uniform).any():
		return None
	if float(np.std(z_uniform)) <= 1e-12:
		return None

	if n_uniform >= 4:
		window = np.hanning(n_uniform)
	else:
		window = np.ones(n_uniform, dtype=float)
	win_energy = float(np.sum(window * window))
	if win_energy <= 1e-12:
		return None

	fs = 1.0 / dt_med
	xw = z_uniform * window
	spec = np.fft.rfft(xw)
	freqs = np.fft.rfftfreq(n_uniform, d=dt_med)
	if freqs.size < 2:
		return None
	psd = (np.abs(spec) ** 2) / (fs * win_energy)
	if n_uniform % 2 == 0:
		if psd.size > 2:
			psd[1:-1] *= 2.0
	else:
		if psd.size > 1:
			psd[1:] *= 2.0

	min_p = max(1e-6, float(min_period))
	max_p = max(min_p + 1e-6, float(max_period))
	f_low = 1.0 / max_p
	f_high = 1.0 / min_p
	band = (freqs > 0.0) & (freqs >= f_low) & (freqs <= f_high)
	if not np.any(band):
		band = freqs > 0.0
	if not np.any(band):
		return None

	f_band = freqs[band]
	psd_band = psd[band]
	if f_band.size >= 2:
		m0 = float(np.trapz(psd_band, f_band))
	else:
		df = float(freqs[1] - freqs[0]) if freqs.size >= 2 else 0.0
		m0 = float(psd_band[0] * max(0.0, df))
	if (not np.isfinite(m0)) or m0 <= 0.0:
		return None
	return float(4.0 * np.sqrt(m0))


def _spectral_hm0_and_period(
	t_arr: np.ndarray,
	z_arr: np.ndarray,
	min_period: float,
	max_period: float,
):
	"""一次 rfft 同时给出 Hm0 与谱峰周期 Tp。

	R6.14 合并：`_spectral_hm0` 与 `_spectral_peak_period` 原先各自做一遍
	“均匀重采样 → 去均值 → Hann 加窗 → rfft”，前处理与频谱完全相同，
	属于同序列双 FFT（开启 `zc_probe_spec_enable` 时每探针浪费一倍）。
	这里只算一次，PSD 归一后同时用于 m0 积分与谱峰搜索（峰值位置不受单调
	归一化影响）。语义与原两个函数一致：谱峰取不到时返回 None，m0 在频带为
	空时退回全正频带。

	返回 (hm0, tp) 或 None。
	"""
	if t_arr is None or z_arr is None:
		return None
	if t_arr.size < 8 or z_arr.size < 8:
		return None
	dt = np.diff(t_arr)
	dt = dt[np.isfinite(dt) & (dt > 0.0)]
	if dt.size == 0:
		return None
	dt_med = float(np.median(dt))
	if not np.isfinite(dt_med) or dt_med <= 0.0:
		return None

	t0 = float(t_arr[0])
	t1 = float(t_arr[-1])
	span = t1 - t0
	if not np.isfinite(span) or span <= dt_med * 4.0:
		return None

	n_uniform = int(np.floor(span / dt_med)) + 1
	n_uniform = max(n_uniform, 8)
	max_uniform = 20000
	if n_uniform > max_uniform:
		n_uniform = max_uniform
		dt_med = span / float(max_uniform - 1)
	if dt_med <= 0.0:
		return None

	t_uniform = t0 + np.arange(n_uniform, dtype=float) * dt_med
	z_uniform = np.interp(t_uniform, t_arr, z_arr)
	z_uniform = z_uniform - float(np.mean(z_uniform))
	if not np.isfinite(z_uniform).any():
		return None
	if float(np.std(z_uniform)) <= 1e-12:
		return None

	if n_uniform >= 4:
		window = np.hanning(n_uniform)
	else:
		window = np.ones(n_uniform, dtype=float)
	win_energy = float(np.sum(window * window))
	if win_energy <= 1e-12:
		return None

	fs = 1.0 / dt_med
	spec = np.fft.rfft(z_uniform * window)
	freqs = np.fft.rfftfreq(n_uniform, d=dt_med)
	if freqs.size < 2:
		return None
	psd = (np.abs(spec) ** 2) / (fs * win_energy)
	if n_uniform % 2 == 0:
		if psd.size > 2:
			psd[1:-1] *= 2.0
	else:
		if psd.size > 1:
			psd[1:] *= 2.0

	min_p = max(1e-6, float(min_period))
	max_p = max(min_p + 1e-6, float(max_period))
	f_low = 1.0 / max_p
	f_high = 1.0 / min_p
	band = (freqs > 0.0) & (freqs >= f_low) & (freqs <= f_high)

	# ---- 谱峰周期 ----
	tp = None
	if np.any(band):
		p = np.full_like(psd, -np.inf, dtype=float)
		p[band] = psd[band]
		idx = int(np.argmax(p))
		if np.isfinite(p[idx]) and p[idx] > 0.0 and freqs[idx] > 0.0:
			tp = float(1.0 / freqs[idx])

	# ---- m0 → Hm0（频带为空时退回全正频带，与原 _spectral_hm0 一致）----
	band_m0 = band if np.any(band) else (freqs > 0.0)
	if not np.any(band_m0):
		return None
	f_band = freqs[band_m0]
	psd_band = psd[band_m0]
	if f_band.size >= 2:
		m0 = float(np.trapz(psd_band, f_band))
	else:
		df = float(freqs[1] - freqs[0]) if freqs.size >= 2 else 0.0
		m0 = float(psd_band[0] * max(0.0, df))
	if (not np.isfinite(m0)) or m0 <= 0.0:
		return None
	return float(4.0 * np.sqrt(m0)), tp


def _fuse_values(
	values: Sequence[float],
	mode: str,
	trim_ratio: float,
	weights: Optional[Sequence[float]] = None,
) -> Optional[float]:
	"""对多探针结果做稳健融合。"""
	vals_all = np.asarray(list(values), dtype=float)
	if vals_all.size <= 0:
		return None
	mask = np.isfinite(vals_all)
	arr = vals_all[mask]
	if arr.size <= 0:
		return None
	if arr.size == 1:
		return float(arr[0])

	mode_l = (mode or "median").lower()
	if mode_l in ("weighted", "weighted_mean"):
		if weights is None:
			return float(np.mean(arr))
		w_all = np.asarray(list(weights), dtype=float)
		if w_all.size != vals_all.size:
			return float(np.mean(arr))
		w = w_all[mask]
		w = np.where(np.isfinite(w) & (w > 0.0), w, 0.0)
		w_sum = float(np.sum(w))
		if w_sum <= 1e-12:
			return float(np.mean(arr))
		return float(np.sum(arr * w) / w_sum)
	if mode_l == "mean":
		return float(np.mean(arr))
	if mode_l in ("trimmed_mean", "trim", "truncated_mean"):
		r = min(0.45, max(0.0, float(trim_ratio)))
		n_trim = int(np.floor(arr.size * r))
		if n_trim * 2 >= arr.size:
			return float(np.median(arr))
		arr_s = np.sort(arr)
		arr_s = arr_s[n_trim : arr.size - n_trim]
		if arr_s.size <= 0:
			return float(np.median(arr))
		return float(np.mean(arr_s))
	# 默认中位数融合，抑制异常探针瞬时跳变。
	return float(np.median(arr))


def _adaptive_min_waves(
	base_min_waves: int,
	window_sec: float,
	probe_metrics: Sequence[dict],
) -> int:
	"""根据海况与窗口可观测波数自适应设置最小有效波数。"""
	base = max(1, int(base_min_waves))
	if not probe_metrics:
		return base

	tp_vals = np.asarray([float(m.get("tp", float("nan"))) for m in probe_metrics], dtype=float)
	tp_vals = tp_vals[np.isfinite(tp_vals) & (tp_vals > 1e-6)]
	hm0_vals = np.asarray([float(m.get("hm0_spec", float("nan"))) for m in probe_metrics], dtype=float)
	hm0_vals = hm0_vals[np.isfinite(hm0_vals) & (hm0_vals > 0.0)]

	tp_med = float(np.median(tp_vals)) if tp_vals.size > 0 else max(1e-6, float(window_sec) / float(base))
	hm0_med = float(np.median(hm0_vals)) if hm0_vals.size > 0 else 0.0

	waves_available = max(1.0, float(window_sec) / max(1e-6, tp_med))
	# 不让阈值超过窗口内“可观测波数”的 85%，避免长周期海况被门控卡死。
	waves_cap = max(3, int(np.floor(0.85 * waves_available)))

	# 海况越强（Hm0 越大）可适当降低最小波数要求，反之提高稳定性要求。
	if hm0_med >= 2.0:
		sea_factor = 0.70
	elif hm0_med >= 1.5:
		sea_factor = 0.80
	elif hm0_med >= 1.0:
		sea_factor = 0.90
	elif hm0_med >= 0.6:
		sea_factor = 1.00
	else:
		sea_factor = 1.15

	dynamic = int(round(float(base) * sea_factor))
	dynamic = max(3, dynamic)
	dynamic = min(dynamic, waves_cap)
	return int(dynamic)


def _adaptive_fuse_probe_metrics(probe_metrics: Sequence[dict], trim_ratio: float):
	"""根据探针间离散度自适应选择融合策略。"""
	hs_vals = [float(m["hs_h13"]) for m in probe_metrics]
	tp_vals = [float(m["tp"]) for m in probe_metrics]
	tp_spec_vals = [float(m.get("tp_spec", m["tp"])) for m in probe_metrics]
	hm0_vals = [float(m["hm0_spec"]) for m in probe_metrics]
	nw_vals = [float(m["n_waves"]) for m in probe_metrics]
	weights = [max(1.0, float(m["samples"])) * max(1.0, float(m["n_waves"])) for m in probe_metrics]

	hs_arr = np.asarray(hs_vals, dtype=float)
	hs_mean = float(np.mean(np.abs(hs_arr))) if hs_arr.size > 0 else 0.0
	rel_spread = float(np.std(hs_arr) / max(1e-6, hs_mean))
	n_probe = len(probe_metrics)

	if n_probe >= 4 and rel_spread <= 0.10:
		mode_used = "weighted_mean"
		hs_f = _fuse_values(hs_vals, "weighted_mean", trim_ratio, weights)
		tp_f = _fuse_values(tp_vals, "weighted_mean", trim_ratio, weights)
		tp_spec_f = _fuse_values(tp_spec_vals, "weighted_mean", trim_ratio, weights)
		hm0_f = _fuse_values(hm0_vals, "weighted_mean", trim_ratio, weights)
		nw_f = _fuse_values(nw_vals, "weighted_mean", trim_ratio, weights)
	elif n_probe >= 3 and rel_spread <= 0.22:
		mode_used = "trimmed_mean"
		r = min(0.35, max(0.10, float(trim_ratio)))
		hs_f = _fuse_values(hs_vals, "trimmed_mean", r)
		tp_f = _fuse_values(tp_vals, "trimmed_mean", r)
		tp_spec_f = _fuse_values(tp_spec_vals, "trimmed_mean", r)
		hm0_f = _fuse_values(hm0_vals, "trimmed_mean", r)
		nw_f = _fuse_values(nw_vals, "trimmed_mean", r)
	else:
		mode_used = "median"
		hs_f = _fuse_values(hs_vals, "median", trim_ratio)
		tp_f = _fuse_values(tp_vals, "median", trim_ratio)
		tp_spec_f = _fuse_values(tp_spec_vals, "median", trim_ratio)
		hm0_f = _fuse_values(hm0_vals, "median", trim_ratio)
		nw_f = _fuse_values(nw_vals, "median", trim_ratio)

	return hs_f, tp_f, tp_spec_f, hm0_f, nw_f, mode_used, rel_spread


def _adaptive_fuse_height_metrics(probe_metrics: Sequence[dict], trim_ratio: float):
	"""对 H1/3 与 Hm0 做独立稳健融合，避免被周期稳定性权重拖低。"""
	hs_vals = [float(m["hs_h13"]) for m in probe_metrics]
	hm0_vals = [float(m["hm0_spec"]) for m in probe_metrics]
	hs_arr = np.asarray(hs_vals, dtype=float)
	hs_mean = float(np.mean(np.abs(hs_arr))) if hs_arr.size > 0 else 0.0
	rel_spread = float(np.std(hs_arr) / max(1e-6, hs_mean))
	n_probe = len(probe_metrics)

	# H 侧优先稳健性而非 samples*n_waves 权重，避免长窗口下低 H 探针被过度放大。
	if n_probe >= 4 and rel_spread <= 0.10:
		mode_used = "trimmed_mean"
		r = min(0.25, max(0.10, float(trim_ratio) * 0.75))
		hs_f = _fuse_values(hs_vals, "trimmed_mean", r)
		hm0_f = _fuse_values(hm0_vals, "trimmed_mean", r)
	elif n_probe >= 3 and rel_spread <= 0.22:
		mode_used = "trimmed_mean"
		r = min(0.35, max(0.10, float(trim_ratio)))
		hs_f = _fuse_values(hs_vals, "trimmed_mean", r)
		hm0_f = _fuse_values(hm0_vals, "trimmed_mean", r)
	else:
		mode_used = "median"
		hs_f = _fuse_values(hs_vals, "median", trim_ratio)
		hm0_f = _fuse_values(hm0_vals, "median", trim_ratio)

	return hs_f, hm0_f, mode_used, rel_spread


def _sorted_probe_values(values: Sequence[float], pad_to: int = 5) -> Sequence[float]:
	"""返回升序探针值并补齐到固定长度，便于日志分析分布形状。"""
	arr = np.asarray(list(values), dtype=float)
	arr = arr[np.isfinite(arr)]
	if arr.size <= 0:
		return [float("nan")] * max(0, int(pad_to))
	arr = np.sort(arr)
	out = [float(v) for v in arr.tolist()]
	while len(out) < int(pad_to):
		out.append(float("nan"))
	return out[: int(pad_to)]


def _upper_envelope_mean(values: Sequence[float], top_ratio: float) -> Optional[float]:
	"""取上包络均值：对升序值取上半区/上分位部分的均值。"""
	arr = np.asarray(list(values), dtype=float)
	arr = arr[np.isfinite(arr)]
	if arr.size <= 0:
		return None
	arr = np.sort(arr)
	ratio = min(1.0, max(0.4, float(top_ratio)))
	n_take = max(2, int(np.ceil(arr.size * ratio))) if arr.size >= 3 else arr.size
	return float(np.mean(arr[-n_take:]))


def _apply_high_sea_height_envelope(
	probe_metrics: Sequence[dict],
	hs_base: float,
	hm0_base: float,
	enable: bool,
	hm0_threshold: float,
	hm0_severe_threshold: float,
	top_ratio: float,
	blend_high: float,
	blend_severe: float,
	gate_hm0: Optional[float] = None,
):
	"""高海况下对 H 融合施加偏上包络，避免 median/trimmed_mean 系统性偏低。

	gate_hm0：当逐探针谱 Hm0 不可用（A 链瘦身）时用作海况门限的替代 Hm0（通常传集合谱 Hm0）。
	"""
	hs_vals = [float(m["hs_h13"]) for m in probe_metrics]
	hm0_vals = [float(m["hm0_spec"]) for m in probe_metrics]
	hs_sorted = _sorted_probe_values(hs_vals, pad_to=5)
	hm0_sorted = _sorted_probe_values(hm0_vals, pad_to=5)
	upper_hs = _upper_envelope_mean(hs_vals, top_ratio)
	upper_hm0 = _upper_envelope_mean(hm0_vals, top_ratio)
	hm0_arr = np.asarray(hm0_vals, dtype=float)
	hm0_arr = hm0_arr[np.isfinite(hm0_arr) & (hm0_arr > 0.0)]
	hm0_med = float(np.median(hm0_arr)) if hm0_arr.size > 0 else float("nan")
	if (not np.isfinite(hm0_med)) and gate_hm0 is not None and np.isfinite(gate_hm0) and gate_hm0 > 0.0:
		hm0_med = float(gate_hm0)
	alpha = 0.0
	mode = "base"
	if enable and np.isfinite(hm0_med):
		if hm0_med >= float(hm0_severe_threshold):
			alpha = min(1.0, max(0.0, float(blend_severe)))
			mode = "upper_env_severe"
		elif hm0_med >= float(hm0_threshold):
			alpha = min(1.0, max(0.0, float(blend_high)))
			mode = "upper_env_high"
	hs_out = float(hs_base)
	hm0_out = float(hm0_base)
	if alpha > 0.0 and upper_hs is not None and np.isfinite(upper_hs):
		hs_out = float((1.0 - alpha) * float(hs_base) + alpha * float(upper_hs))
	if alpha > 0.0 and upper_hm0 is not None and np.isfinite(upper_hm0):
		hm0_out = float((1.0 - alpha) * float(hm0_base) + alpha * float(upper_hm0))
	return hs_out, hm0_out, mode, float(alpha), upper_hs, upper_hm0, hs_sorted, hm0_sorted


def _update_running_median(history: deque, value: float, window: int) -> float:
	"""维护短窗中值滤波历史并返回滤波结果。"""
	history.append(float(value))
	win = max(1, int(window))
	if win % 2 == 0:
		win += 1
	while len(history) > win:
		history.popleft()
	if not history:
		return float(value)
	vals = np.asarray(list(history), dtype=float)
	vals = vals[np.isfinite(vals)]
	if vals.size <= 0:
		return float(value)
	return float(np.median(vals))


def _should_persist_auto_centers(n_centers: int, n_points: int) -> bool:
	"""R4.1 修复：稀疏首帧使网格退化为单中位探针，此时不持久化，待点数充足的
	一帧再建网格并持久化（防整轮卡死单探针；r51sp 事故）。

	R5.3 修正：原判据 `n_centers>=2 or n_points>=8` 在**设计工况本身**就会失效——
	2×2 m 视场、4 点/帧（R3.4/R3.7/R3.8 主表配置）下 nx×ny=1×1 ⇒ n_centers=1 且
	n_points=4<8，两个条件都不满足 ⇒ auto_centers 永不持久化 ⇒ 每帧用当帧 bbox
	重建盒心 ⇒ probe_series 随之重建/清空 ⇒ 300 s 窗口内只剩 24 个样本（实测
	0.08 Hz），集合谱与时域方差同时失真。

	正确判据应区分「用户显式配了单探针网格」与「首帧太稀疏被动退化」：
	  * 显式 nx×ny 网格（n_centers>=1 且点云足够构成网格）：持久化；
	  * 真正的稀疏退化（n_points<8 且因此塌成单探针）：不持久化，等好帧重建。
	因此改为：n_points>=8 → 持久化（原逻辑）；否则只要 n_centers>=1 且**点云非空**
	也持久化——因为 4 点/帧是设计工况，不是异常。塌缩风险由 n_points>=2 兜底
	（0/1 点帧才算真正无信息）。
	"""
	if int(n_points) >= 8:
		return True
	# 少点帧：只要确实建出了探针（含显式 1×1 网格）就持久化，避免每帧重建。
	# 仅当点云几乎为空（<2 点）时才不持久化，等下一帧重建。
	return bool(int(n_centers) >= 1 and int(n_points) >= 2)


def _build_auto_probe_centers(
        x: np.ndarray, y: np.ndarray, nx: int = 7, ny: int = 7,
        partition: str = "grid",
) -> Tuple[np.ndarray, Optional[np.ndarray]]:
	"""全域探针网格：按 x/y 分位边界划分 nx×ny 网格，各单元中心为一个探针。

	零上跨法、探针阵列测向与集合谱共用同一批全域探针（替代旧十字 5 探针）。
	"""
	if x.size <= 0 or y.size <= 0:
		return np.empty((0, 2), dtype=float), None
	if x.size < 8 or y.size < 8:
		return np.array([[float(np.median(x)), float(np.median(y))]], dtype=float), None
	try:
		if partition == "kdtree" and build_probe_partition is not None:
			return build_probe_partition(x, y, nx, ny)
		from wave_reconstruction_method_probe_grid import build_grid_centers
		centers = build_grid_centers(x, y, nx, ny)
	except Exception:
		x_pct = np.percentile(x, [20.0, 50.0, 80.0])
		y_pct = np.percentile(y, [20.0, 50.0, 80.0])
		centers = np.array(
			[[x_pct[1], y_pct[1]], [x_pct[0], y_pct[1]], [x_pct[2], y_pct[1]],
			 [x_pct[1], y_pct[0]], [x_pct[1], y_pct[2]]], dtype=float)
	if centers.size <= 0:
		return np.array([[float(np.median(x)), float(np.median(y))]], dtype=float), None
	return centers, None
def _compute_probe_metrics(
	t_arr: np.ndarray,
	z_arr: np.ndarray,
	zc_min_period: float,
	zc_max_period: float,
	zc_smooth_window: int,
	zc_tp_mean_coeff: float,
	compute_spectrum: bool = True,
	zc_smooth_window_sec: float = 0.0,
	zc_extrema_interp_enable: bool = False,
	zc_smooth_max_support_frac: float = 0.0,
) -> Optional[Tuple[float, float, float, int, float, float]]:
	"""从单个探针时间序列计算 (H1/3, Tp_zc, Hm0_spec, n_waves, Tp_spec, Tm)。

	其中 Tp_zc 仅保留为内部对照量，外部主口径发布使用 Tp_spec；
	Tm 为零上跨平均周期（有效波周期的均值，不带系数）。
	compute_spectrum=False 时跳过本探针的两次 FFT（Hm0_spec/Tp_spec 返回 NaN），
	由调用方改用集合谱提供 Hm0/Tp（A 链瘦身，省 144 次 FFT）。

	``zc_smooth_max_support_frac`` > 0 时启用 R6.13 周期守卫：先用**未滤波**
	序列粗估零上跨周期，若中值窗全支撑 ``(win-1)*dt`` 超过 ``frac*T`` 则收缩
	窗口（可为 0 = 关闭）。用于消除粗采样下的系统性削峰低估。
	"""
	if t_arr is None or z_arr is None:
		return None
	if t_arr.size < 8 or z_arr.size < 8:
		return None

	z_work = np.asarray(z_arr, dtype=float)
	if z_work.size < 8:
		return None

	sample_dt = float(np.median(np.diff(t_arr))) if t_arr.size > 1 else 0.0
	period_guard = 0.0
	if zc_smooth_max_support_frac > 0.0:
		period_guard = _quick_mean_period(t_arr, z_work)
	win = _resolve_smooth_window(sample_dt, zc_smooth_window, zc_smooth_window_sec,
								 period_sec=period_guard,
								 max_support_frac=zc_smooth_max_support_frac)
	if win >= 3:
		if win % 2 == 0:
			win += 1
		pad = win // 2
		z_pad = np.pad(z_work, (pad, pad), mode="edge")
		# 滑动窗中值：as_strided 视图 + 单次 median，避免逐点 np.median 的开销
		sw = as_strided(z_pad, shape=(z_work.size, win), strides=(z_pad.strides[0],) * 2)
		z_work = np.median(sw, axis=1)

	z_d = z_work - float(np.mean(z_work))
	if not np.isfinite(z_d).any():
		return None
	if float(np.std(z_d)) <= 1e-12:
		return None
	hm0_spec = float("nan")
	_tp_spec_raw = None
	if compute_spectrum:
		# R6.14：Hm0 与谱峰周期由同一次 rfft 给出（原先各算一遍）
		_res_spec = _spectral_hm0_and_period(
			t_arr, z_d, zc_min_period, zc_max_period)
		if _res_spec is None:
			return None
		hm0_spec, _tp_spec_raw = _res_spec

	# 零上跨：向量化检测（负→非负且帧间隔为正），跨点时刻线性插值
	dt_all = np.diff(t_arr)
	up_mask = (z_d[:-1] < 0.0) & (z_d[1:] >= 0.0) & (dt_all > 0.0)
	idx = np.flatnonzero(up_mask)
	if idx.size < 2:
		return None
	z_up = z_d[idx]
	z_next = z_d[idx + 1]
	alpha = (-z_up) / (z_next - z_up + 1e-12)
	cross_times = t_arr[idx] + alpha * dt_all[idx]
	T = np.diff(cross_times)

	# 单波波高：相邻跨点间段 [idx[m]+1, idx[m+1]] 的极差。
	starts = idx[:-1] + 1
	if zc_extrema_interp_enable:
		# 用三点抛物线修正段内峰/谷高度，抵消离散采样对极值的削峰。
		# 全向量化：一次求段内极值位置 + 含闭式顶点的极值修正。
		ends = idx[1:].copy()
		_sentinel = int(idx[-1]) + 1
		if _sentinel < z_d.size:
			ends[-1] = _sentinel - 1
		lengths = ends - starts + 1
		keep = lengths > 0
		if np.any(keep):
			_st = starts[keep]
			_en = ends[keep]
			_lg = lengths[keep]
			_shift = int(_st[0])
			_off = _st - _shift
			_vals = z_d[_shift:int(_en[-1]) + 1]
			_groups = np.repeat(np.arange(_lg.size), _lg)
			_gmax = np.maximum.reduceat(_vals, _off)
			_gmin = np.minimum.reduceat(_vals, _off)
			_pos_max = _first_index_per_group(_vals == np.repeat(_gmax, _lg), _groups) + _shift
			_pos_min = _first_index_per_group(_vals == np.repeat(_gmin, _lg), _groups) + _shift
			_peak = _refine_extremum_values(t_arr, z_d, _pos_max, "max")
			_trough = _refine_extremum_values(t_arr, z_d, _pos_min, "min")
			Hi_all = _peak - _trough
		else:
			Hi_all = np.zeros(0, dtype=float)
	else:
		_sentinel = int(idx[-1]) + 1
		if _sentinel < z_d.size:
			_st_aug = np.append(starts, _sentinel)
			seg_max = np.maximum.reduceat(z_d, _st_aug)[: starts.size]
			seg_min = np.minimum.reduceat(z_d, _st_aug)[: starts.size]
		else:
			seg_max = np.maximum.reduceat(z_d, starts)
			seg_min = np.minimum.reduceat(z_d, starts)
		Hi_all = seg_max - seg_min

	valid = np.isfinite(T) & (T >= zc_min_period) & (T <= zc_max_period) & (Hi_all > 0.0)
	if not np.any(valid):
		return None
	Hs_sel = Hi_all[valid]
	valid_T = T[valid]

	Hs_arr = np.sort(Hs_sel)[::-1]
	n_top = max(1, Hs_arr.size // 3)
	Hs_h13 = float(np.mean(Hs_arr[:n_top]))
	mean_T = float(np.mean(valid_T))
	tp_coeff = max(0.1, float(zc_tp_mean_coeff))
	Tp_zc = float(tp_coeff * mean_T)
	Tp_spec = float(_tp_spec_raw) if _tp_spec_raw is not None else float("nan")
	if compute_spectrum and not np.isfinite(Tp_spec):
		Tp_spec = Tp_zc
	n_waves = int(valid_T.size)
	if not np.isfinite(Hs_h13) or not np.isfinite(Tp_zc):
		return None
	if compute_spectrum and (not np.isfinite(hm0_spec) or not np.isfinite(Tp_spec)):
		return None
	return Hs_h13, Tp_zc, float(hm0_spec), n_waves, float(Tp_spec), mean_T


def _estimate_probe_array_direction(
	probe_series: Sequence[Sequence[Tuple[float, float]]],
	centers: np.ndarray,
	tp_sec: float,
	min_span_sec: float = 120.0,
	min_corr: float = 0.25,
	max_lag_sec: float = 12.0,
	band_lo: float = 0.6,
	band_hi: float = 1.5,
	speed_tol: float = 2.0,
	diag: Optional[dict] = None,
):
	"""十字探针阵正交基线 (C-E / C-N) 带通互相关时滞测向。

	R6.33：新增**两条物理约束**（原先完全没有，导致低波高时方向随机）：
	  ① 时滞搜索窗按 ``|τ| ≤ d·band_hi/cp_p`` 收窄（原先硬编码 ±12 s）；
	  ② 求出 (τx,τy) 后必须满足 ``|u| = 1/c`` 落在带通对应的相速区间
	     ``[band_lo, band_hi]/cp_p``（缩放 ``speed_tol`` 倍容差）。
	     ``speed_tol`` 越大越宽松；1.0 表示严格按带通相速，2.0 允许 2 倍误差。

	波面到达间距 d 的两探针时滞 τ = (d·û)/c_p，两条正交基线取比值后相速度消去：
	θ = atan2(τ_y/Δy, τ_x/Δx)，时滞符号天然消解 180° 歧义。
	带通 [band_lo, band_hi]·f_p 抑制多分量干扰并缓解相位卷绕；取符号相关峰
	（非绝对值峰，避免半波长反相关伪峰）+ 抛物线亚样本细化。

	``diag`` 非 None 时写入失败原因（reason/各中间量），供上层 loginfo 打点。

	返回 (dir_deg, tau_x, tau_y, corr_x, corr_y, d_x, d_y) 或 None。
	"""

	def _fail(reason, **kw):
		if diag is not None:
			diag['reason'] = reason
			diag.update(kw)
		return None

	if centers is None or centers.shape[0] < 3:
		return _fail('centers_lt3', n_centers=(0 if centers is None else int(centers.shape[0])))
	if not np.isfinite(tp_sec) or tp_sec <= 0.5:
		return _fail('bad_tp', tp=float(tp_sec))
	n_probe = min(len(probe_series), int(centers.shape[0]))
	if n_probe < 3:
		return _fail('probe_lt3', n_probe=int(n_probe))
	# R6.14：本函数内部只做一次序列→数组转换，供长度统计、基线筛选与互相关共用。
	_pz = [_as_tz_pair(_s) for _s in probe_series]

	def _plen(i):
		_ap = _pz[i]
		return 0 if _ap is None else int(_ap[0].size)

	if diag is not None:
		diag['n_probe'] = int(n_probe)
		diag['lens'] = [_plen(i) for i in range(min(8, len(_pz)))]
		diag['spans'] = [round(float(_pz[i][0][-1] - _pz[i][0][0]), 1)
						 if (_pz[i] is not None and _pz[i][0].size > 1) else 0.0
						 for i in range(min(8, len(_pz)))]
	cx0 = float(np.mean(centers[:n_probe, 0]))
	cy0 = float(np.mean(centers[:n_probe, 1]))
	i_c = int(np.argmin(np.hypot(centers[:n_probe, 0] - cx0, centers[:n_probe, 1] - cy0)))
	# 防卷绕门限：基线超过 0.45·λp 时相关峰可能落在错误周期；基线在门限内取最长（分辨率最高）
	lambda_p = 9.81 * float(tp_sec) ** 2 / (2.0 * math.pi)
	max_baseline = 0.45 * lambda_p
	# 基线选择通用化（R3.1 修复）：不再要求严格同行/同列（kd-tree 中心为数据驱动
	# 非规则点，旧"最小邻距一半"容差会恒选空 → probe_dir 无发布）。改用偏角判据：
	# E=+x 半平面内横向偏角 ≤30°（|dy|≤0.577·dx）视为"东向基线"，N 同理；取门限内最长。
	x_cands, y_cands = [], []
	for i in range(n_probe):
		if i == i_c:
			continue
		dx = float(centers[i, 0] - centers[i_c, 0])
		dy = float(centers[i, 1] - centers[i_c, 1])
		if dx > 0.5 and abs(dy) <= 0.577 * dx:
			x_cands.append(i)
		if dy > 0.5 and abs(dx) <= 0.577 * dy:
			y_cands.append(i)

	def _pick_baseline(cands, axis):
		"""在基线门限内选**序列足够长**的最长基线。

		R5.16：原实现只按"最长"选，会选到刚启用（序列不足 64 样本）的远格，
		导致 `_pair_lag` 直接返回 None ⇒ probe_dir 无解。
		实测 `[probe_dir] 无解 reason=pair_len_lt64_y d_x=7.0 d_y=6.0`。
		现在先筛"序列长度 ≥ 64"的候选，再取其中最长；都太短才退回全部候选
		（让 _pair_lag 自己判失败并给出诊断）。
		"""
		if not cands:
			return -1
		ok = [i for i in cands
			  if float(centers[i, axis] - centers[i_c, axis]) <= max_baseline]
		if not ok:
			return -1
		long_ok = [i for i in ok if _plen(i) >= 64]
		pool = long_ok if long_ok else ok
		pool.sort(key=lambda i: float(centers[i, axis] - centers[i_c, axis]))
		return int(pool[-1])

	i_e = _pick_baseline(x_cands, 0)
	i_n = _pick_baseline(y_cands, 1)
	if diag is not None:
		diag['n_xcand'] = len(x_cands)
		diag['n_ycand'] = len(y_cands)
		diag['max_baseline_m'] = round(max_baseline, 1)
	if i_e < 0 or i_n < 0:
		return _fail('no_orthogonal_baseline', i_e=int(i_e), i_n=int(i_n))
	d_x = float(centers[i_e, 0] - centers[i_c, 0])
	d_y = float(centers[i_n, 1] - centers[i_c, 1])
	if d_x <= 0.5 or d_y <= 0.5:
		return _fail('baseline_too_short', d_x=round(d_x, 2), d_y=round(d_y, 2))
	if diag is not None:
		diag['d_x'] = round(d_x, 2)
		diag['d_y'] = round(d_y, 2)

	# ── R6.33：把时滞搜索窗收进**物理可能区间** ────────────────────────
	# 平面波时滞 τ = d·cosθ/c，带通 f ∈ [band_lo, band_hi]·f_p ⇒
	#   c ∈ [cp_p/band_hi, cp_p/band_lo]，cp_p = g·Tp/(2π)
	# ⇒ 单轴 |τ| ≤ d·band_hi/cp_p。
	# 旧实现硬编码 ±max_lag_sec(=12 s)：基线 7 m、Tp=5 s（cp_p=7.8 m/s）时
	# 物理上只能 ±1.35 s，搜索窗宽了近 9 倍 ⇒ 噪声下几乎必然落到错误周期。
	# 实测后果：Hs≈0.14 m 时 dir 在 ±180° 全域随机跳
	# （7.7° → −73.5° → 73.2° → −115.9° → 104.7° → −85.0° …），
	# 而它又是三口径融合的参考分支 ⇒ 整条浪向链路被拖乱。
	cp_p = max(0.1, 9.80665 * float(tp_sec) / (2.0 * math.pi))
	lag_lim_x = min(float(max_lag_sec), float(band_hi) * d_x / cp_p)
	lag_lim_y = min(float(max_lag_sec), float(band_hi) * d_y / cp_p)
	if diag is not None:
		diag['cp_p'] = round(cp_p, 2)
		diag['lag_lim'] = [round(lag_lim_x, 3), round(lag_lim_y, 3)]

	def _pair_lag(i_a: int, i_b: int, tag: str = "x", lag_lim: float = None):
		"""探针 b 相对 a 的传播时滞（秒）与归一化相关峰值。"""
		pa = _pz[i_a]
		pb = _pz[i_b]
		if _plen(i_a) < 64 or _plen(i_b) < 64:
			if diag is not None:
				diag['reason'] = 'pair_len_lt64_' + tag
				diag['pair_len_' + tag] = [int(_plen(i_a)), int(_plen(i_b))]
			return None
		ta, za = pa
		tb, zb = pb
		lo = max(ta[0], tb[0])
		hi = min(ta[-1], tb[-1])
		if hi - lo < min_span_sec:
			if diag is not None:
				diag['reason'] = 'pair_overlap_lt_' + tag
				diag['pair_overlap_' + tag] = round(float(hi - lo), 1)
				diag['min_span_sec'] = float(min_span_sec)
			return None
		d_med = float(np.median(np.diff(ta)))
		dt = min(0.5, max(0.05, d_med))
		fg = np.arange(lo, hi, dt)
		ag = np.interp(fg, ta, za)
		bg = np.interp(fg, tb, zb)
		fp = 1.0 / float(tp_sec)
		n_fft = fg.size
		A = np.fft.rfft(ag - float(np.mean(ag)))
		B = np.fft.rfft(bg - float(np.mean(bg)))
		f = np.fft.rfftfreq(n_fft, dt)
		kp = (f < band_lo * fp) | (f > band_hi * fp)
		A[kp] = 0.0
		B[kp] = 0.0
		a0 = np.fft.irfft(A, n_fft)
		b0 = np.fft.irfft(B, n_fft)
		a0 = a0 - float(np.mean(a0))
		b0 = b0 - float(np.mean(b0))
		den = float(np.std(a0) * np.std(b0))
		if den <= 1e-9:
			return None
		_lim = float(max_lag_sec) if lag_lim is None else float(lag_lim)
		ml = max(2, int(_lim / dt))
		if n_fft <= 2 * ml + 4:
			if diag is not None:
				diag['reason'] = 'series_too_short_for_lag_' + tag
				diag['n_fft_' + tag] = int(n_fft)
				diag['ml_' + tag] = int(ml)
			return None

		def cc(L: int) -> float:
			if L >= 0:
				return float(np.dot(a0[: n_fft - L], b0[L:]) / (n_fft - L))
			return float(np.dot(a0[-L:], b0[: n_fft + L]) / (n_fft + L))

		L_best = max(range(-ml, ml + 1), key=cc)
		cval = cc(L_best) / den
		if cval < min_corr or abs(L_best) >= ml:
			if diag is not None:
				diag['reason'] = 'low_corr_' + tag
				diag['corr_' + tag] = round(float(cval), 3)
				diag['min_corr'] = float(min_corr)
			return None
		y0, y1, y2 = cc(L_best - 1), cc(L_best), cc(L_best + 1)
		d2 = y0 - 2.0 * y1 + y2
		sub = 0.5 * (y0 - y2) / d2 if abs(d2) > 1e-12 else 0.0
		return (L_best + sub) * dt, cval

	rx = _pair_lag(i_c, i_e, "x", lag_lim_x)
	ry = _pair_lag(i_c, i_n, "y", lag_lim_y)
	if rx is None or ry is None:
		return None
	tau_x, corr_x = rx
	tau_y, corr_y = ry
	ux = tau_x / d_x
	uy = tau_y / d_y
	if abs(ux) < 1e-6 and abs(uy) < 1e-6:
		return None
	# ── R6.33：1/c 自洽性检查（强判据）──────────────────────────────
	# ux = cosθ/c，uy = sinθ/c ⇒ |u| = 1/c 必须落在带通对应的相速区间内：
	#   1/c ∈ [band_lo/cp_p, band_hi/cp_p]
	# 这是**独立于方向**的物理约束：噪声给出的两条时滞几乎不可能同时满足
	# 这个「斜边」关系，因此能一举滤掉随机跳变，而不依赖相关系数大小
	# （实测低波高时 corr 仍可达 0.9 却是纯噪声）。
	u_mag = math.hypot(ux, uy)
	_tol = max(1.0, float(speed_tol))
	u_lo = (float(band_lo) / cp_p) / _tol
	u_hi = (float(band_hi) / cp_p) * _tol
	if diag is not None:
		diag['u_mag'] = round(float(u_mag), 5)
		diag['u_win'] = [round(u_lo, 5), round(u_hi, 5)]
	if not (u_lo <= u_mag <= u_hi):
		if diag is not None:
			diag['reason'] = 'phase_speed_inconsistent'
			diag['u_mag'] = round(float(u_mag), 5)
			diag['u_win'] = [round(u_lo, 5), round(u_hi, 5)]
		return None
	dir_deg = math.degrees(math.atan2(uy, ux))
	return dir_deg, tau_x, tau_y, corr_x, corr_y, d_x, d_y


def update_and_publish_zero_crossing(
	points: np.ndarray,
	stamp,
	detrend: bool,
	zc_series,
	zc_series_mode: str,
	zc_probe_centers: Optional[Sequence[Sequence[float]]],
	zc_probe_radii: Sequence[float],
	zc_probe_min_points: int,
	zc_probe_adaptive_enable: bool,
	zc_use_peak_line: bool,
	zc_line_axis: str,
	zc_window_sec: float,
	zc_min_period: float,
	zc_max_period: float,
	zc_smooth_window: int,
	zc_tp_mean_coeff: float,
	zc_min_waves: int,
	zc_min_waves_adaptive: bool,
	zc_fusion_mode: str,
	zc_trim_ratio: float,
	zc_hs_median_window: int,
	zc_h_upper_env_enable: bool,
	zc_h_upper_env_hm0_thresh: float,
	zc_h_upper_env_hm0_severe_thresh: float,
	zc_h_upper_env_top_ratio: float,
	zc_h_upper_env_blend_high: float,
	zc_h_upper_env_blend_severe: float,
	pub_params_zc,
	publish: bool = True,
	pub_probe_dir=None,
	zc_probe_dir_enable: bool = True,
	zc_probe_dir_period: float = 5.0,
	zc_probe_dir_min_corr: float = 0.15,
	zc_probe_dir_min_span_sec: float = 90.0,
	zc_probe_grid_nx: int = 7,
	zc_probe_grid_ny: int = 7,
	zc_probe_partition: str = "kdtree",
	zc_ensemble_enable: bool = True,
	zc_probe_spec_enable: bool = True,
	zc_hm0_enable: bool = True,
	zc_hs_ts_enable: bool = False,
	zc_hs_ts_min_span_sec: float = 60.0,
	zc_hs_ts_detrend: bool = False,
	pub_params_hs_ts=None,
	zc_hs_tdsig_enable: bool = False,
	zc_hs_tdsig_top_frac: float = 1.0 / 3.0,
	pub_params_hs_tdsig=None,
	pub_params_hs_zc_cal=None,
	zc_h13_c_int: float = 0.0,
	zc_smooth_window_sec: float = 0.0,
	zc_extrema_interp_enable: bool = False,
	zc_smooth_max_support_frac: float = 0.0,
	zc_box_grid_enable: bool = False,
	zc_box_p_max: float = 0.5,
	zc_box_step_m: float = 1.0,
	zc_box_origin_x: float = 0.0,
	zc_box_origin_y: float = -50.0,
	zc_box_x_range: Optional[Tuple[float, float]] = (0.0, 100.0),
	zc_box_y_range: Optional[Tuple[float, float]] = (-50.0, 50.0),
	zc_box_decim_sec: float = 1.0,
	zc_box_max_probes: int = 64,
	zc_box_drop_after: int = 200,
	compute_metrics: bool = True,
) -> Optional[Tuple[float, float]]:
	"""更新代表性水位时间序列并用零上跨法计算 Hs/Tp 后发布（基于原始点云）。

	zc_probe_spec_enable=False：跳过节 144 次逐探针 FFT（Hm0_spec/Tp_spec），
	仅保留时域量 H1/3、Tp_zc、Tm；Hm0 由集合谱提供。代价是失去逐探针谱诊断。

	zc_hm0_enable=False：关闭 ZC Hm0 输出（params_zc[2] 置 NaN）。
	ZC Hm0 = 集合谱 Hm0 × 高海况包络比，与集合谱 Hm0 冗余，故可关闭以简化输出。
	注意：集合谱本身仍会计算——它同时是高海况包络的海况门限（gate_hm0），
	跳过会连带使 H1/3 的包络修正失效。
	"""
	if points is None or points.size == 0:
		return None
	if points.shape[1] < 3:
		return None
	x = points[:, 0]
	y = points[:, 1]
	z = points[:, 2]
	mask = np.isfinite(z)
	if not mask.any():
		return None
	x = x[mask]
	y = y[mask]
	z = z[mask]
	# 可选去趋势：直接在原始点云上拟合平面，避免倾斜导致的均值漂移。
	# R3.1：去趋势仅用于 ZC 上跨零点链；探针序列/集合谱改用原始 z（z_raw，
	# 保留长波——逐帧平面去趋势会削长波倾斜分量，是时域基线偏低的首要嫌疑）
	z_raw = z.copy()
	if detrend:
		A = np.stack((x, y, np.ones_like(x)), axis=1)
		try:
			coef, _, _, _ = np.linalg.lstsq(A, z, rcond=None)
			a, b, c = coef
			z = z - (a * x + b * y + c)
		except Exception:
			pass
	t_now = float(stamp.to_sec()) if hasattr(stamp, "to_sec") else 0.0
	win = max(5.0, float(zc_window_sec))
	cut = t_now - win
	series_mode = (zc_series_mode or "").lower()

	# 解析探针中心；为空时自动生成多探针中心。
	centers = np.empty((0, 2), dtype=float)
	manual_probes = False
	if zc_probe_centers is not None:
		try:
			arr = np.asarray(zc_probe_centers, dtype=float)
			if arr.size > 0:
				centers = arr.reshape(-1, 2)
				manual_probes = True
		except Exception:
			centers = np.empty((0, 2), dtype=float)
	if centers.size > 0:
		mask = np.isfinite(centers).all(axis=1)
		centers = centers[mask]
		manual_probes = centers.size > 0

	# 自动探针中心只在第一次构造，后续复用以保持时间序列一致性。
	auto_centers = np.empty((0, 2), dtype=float)
	if isinstance(zc_series, dict):
		raw_auto = zc_series.get("auto_centers", [])
		try:
			auto_arr = np.asarray(raw_auto, dtype=float)
			if auto_arr.size > 0:
				auto_centers = auto_arr.reshape(-1, 2)
		except Exception:
			auto_centers = np.empty((0, 2), dtype=float)

	_probe_boxes = None
	if centers.size == 0:
		if auto_centers.size > 0:
			centers = auto_centers
		else:
			centers, _probe_boxes = _build_auto_probe_centers(x, y, zc_probe_grid_nx, zc_probe_grid_ny, partition=zc_probe_partition)
			# R4.1 插桩：运行时直证网格构建结果（x 点数 / nx,ny / centers 数与首末行）
			import rospy as _rp2
			_rp2.loginfo_throttle(
				20.0,
				"[PROBECK2] x=%d nx=%d ny=%d partition=%s built=%d first=%s last=%s",
				int(x.size), int(zc_probe_grid_nx), int(zc_probe_grid_ny),
				str(zc_probe_partition), int(centers.shape[0]),
				np.array2string(centers[0]) if centers.shape[0] else "[]",
				np.array2string(centers[-1]) if centers.shape[0] else "[]")
			if centers.size <= 0:
				centers = np.array([[float(np.median(x)), float(np.median(y))]], dtype=float)
		# R4.1 修复：首帧稀疏点（x.size<8）时 _build_auto_probe_centers 会退化
		# 为单中位探针，无条件持久化会让整轮实验卡死在单探针。
		# 稀疏帧不持久化，待点数充足的一帧再建网格并持久化。
		if isinstance(zc_series, dict) and _should_persist_auto_centers(centers.shape[0], int(x.size)):
			zc_series["auto_centers"] = centers.tolist()
			if _probe_boxes is not None:
				zc_series["probe_boxes"] = np.asarray(_probe_boxes, dtype=float).tolist()

	probe_r_arr = np.asarray(list(zc_probe_radii), dtype=float) if zc_probe_radii is not None else np.array([], dtype=float)
	probe_r_arr = probe_r_arr[np.isfinite(probe_r_arr) & (probe_r_arr > 0.0)]
	if probe_r_arr.size == 0:
		probe_r_arr = np.array([0.5, 1.0], dtype=float)
	min_probe = max(1, int(zc_probe_min_points))
	# 自适应兜底半径：根据当帧点密度计算能覆盖 min_probe 个点所需的最小半径（安全系数 1.5），
	# 追加到备选列表末尾；点稀疏时可救活探针，点密集时因更小半径优先而不影响精度。
	if zc_probe_adaptive_enable and x.size > 0:
		_span_x = max(float(np.ptp(x)), 1e-3)
		_span_y = max(float(np.ptp(y)), 1e-3)
		_density = float(x.size) / (_span_x * _span_y)  # points/m²
		if _density > 0:
			_r_adapt = 0.5 * float(np.sqrt(min_probe * 1.5 / _density))
			_r_adapt = min(_r_adapt, 0.5 * max(_span_x, _span_y))  # 上限为半域宽
			probe_r_arr = np.unique(np.append(probe_r_arr, _r_adapt))  # 升序插入，最小优先

	# R5.11：固定栅格模式——盒集合由先验栅格决定，盒心为全局格心，不随帧漂移。
	_grid_mode = False
	if zc_box_grid_enable and isinstance(zc_series, dict) and BoxSeriesStore is not None:
		_store = zc_series.get("box_store")
		if _store is None:
			_store = BoxSeriesStore(
				p_max=zc_box_p_max, keep_sec=win,
				step_m=float(zc_box_step_m),
				origin_x=float(zc_box_origin_x),
				origin_y=float(zc_box_origin_y),
				decim_sec=float(zc_box_decim_sec),
				x_range=zc_box_x_range, y_range=zc_box_y_range,
				drop_after_misses=int(zc_box_drop_after))
			zc_series["box_store"] = _store
		_store.append_frame(t_now, x, y, z_raw)
		_store.prune(t_now)
		# 首次解析出的盒集合作为“上一轮选中集”：有样本的保留，不足上限时补齐。
		# （不能用一次性冻结：注销掉的盒会让集合只减不增，最终退化为单探针）
		_prev = zc_series.get("box_keys")
		centers, _grid_series, _grid_degraded, _keys = resolve_grid_probe_sets(
			_store, zc_probe_centers,
			max_boxes=int(zc_box_max_probes), frozen_keys=_prev)
		if _keys:
			zc_series["box_keys"] = list(_keys)
		# 下游按 deque 使用（popleft 滑窗截断），此处统一转换
		zc_series["probe_series"] = [deque(s) for s in _grid_series]
		zc_series["grid_degraded"] = bool(_grid_degraded)
		_grid_mode = True
		# 决定性诊断：占用格数 / 每格样本数 / 时间跨度 / 帧间隔。
		# 用于区分「格没被命中」和「序列被 gap 规则重置」两种原因。
		try:
			import rospy as _rp3
			_tracked = len(getattr(_store, "_frames", {}))
			_lens = [len(_store.series(k)) for k in list(_keys)[:6]]
			_span = 0.0
			_dbg = "n/a"
			if _keys:
				_k0 = _keys[0]
				_s0 = _store.series(_k0)
				if len(_s0) >= 2:
					_span = float(_s0[-1][0] - _s0[0][0])
				_dbg = ("k=(%d,%d) n=%d s0=%.2f s1=%.2f last_t=%.2f "
						"last_smp=%.2f frames=%d miss=%d") % (
					_k0[0], _k0[1], len(_s0),
					(float(_s0[0][0]) if _s0 else float("nan")),
					(float(_s0[-1][0]) if _s0 else float("nan")),
					float(_store._last_t.get(_k0, float("nan"))),
					float(_store._last_sample_t.get(_k0, float("nan"))),
					int(_store._frames.get(_k0, 0)),
					int(_store._miss.get(_k0, 0)))
			_rp3.loginfo_throttle(
				30.0,
				"[BOXDIAG] tracked=%d selected=%d lens=%s span=%.1fs t_now=%.2f "
				"hit=%d in_region=%d x=[%.1f,%.1f] y=[%.1f,%.1f] pts=%d | %s",
				_tracked, len(_keys), _lens, _span, float(t_now),
				int(getattr(_store, "last_n_hit", -1)),
				int(getattr(_store, "last_n_in_region", -1)),
				getattr(_store, "last_bbox", (0, 0, 0, 0, 0))[0],
				getattr(_store, "last_bbox", (0, 0, 0, 0, 0))[1],
				getattr(_store, "last_bbox", (0, 0, 0, 0, 0))[2],
				getattr(_store, "last_bbox", (0, 0, 0, 0, 0))[3],
				int(getattr(_store, "last_bbox", (0, 0, 0, 0, 0))[4]),
				_dbg)
		except Exception:
			pass

	# 兼容：zc_series 现在优先使用 dict 容器，内部维护多条探针序列。
	if isinstance(zc_series, dict):
		probe_series = zc_series.get("probe_series")
		if not isinstance(probe_series, list):
			probe_series = []
			zc_series["probe_series"] = probe_series
	else:
		probe_series = [zc_series]

	while len(probe_series) < int(centers.shape[0]):
		probe_series.append(deque())
	if len(probe_series) > int(centers.shape[0]):
		del probe_series[int(centers.shape[0]) :]

	# 稀疏帧判断：有效点数 < min_probe*20（当前环境典型值 40）时，窄探针每帧捕获 1-3 个
	# 随机位置的点，z 时序等同随机噪声；直接用全域 z 中值作为该帧唯一探针样本（SNR ≈3×）。
	# R3.2 修复①：稀疏阈值相对化为 探针数×min_probe（原 min_probe×20 在 6×6/36 点
	# 小视场下恒触发稀疏分支 → 仅探针 0 收全局中值、其余 8 探针序列恒空）
	# R3.2 修复②（阈值=1，等效停用）：相对化阈值=18 在重空洞格仍误触发——
	# rn8/mix44 名义剩≈11 点、mix42/mix24≈17 点均 <18，稀疏回退把 9 探针塌缩成
	# 全局中值单序列，会在剂量-响应曲线高剂量端制造伪塌陷。阈值=1 后仅 0 点帧
	# 才可能触发，而上游对 0 点帧已提前 return，故本分支实际永不可达。
	_sparse_thresh = 1
	_is_sparse = z.size < _sparse_thresh

	probe_updated = [False] * len(probe_series)
	if _grid_mode:
		# 栅格模式：本帧样本已由 store 录入，旧路径不得再追加
		probe_updated = [True] * len(probe_series)
	elif not _is_sparse:
		# 正常密度：逐探针中心按半径递增采样
		# kd-tree 盒归属：点按所属探针矩形直接分配（无重叠、全覆盖点云区域）
		_pt_assign = None
		if assign_probe_boxes is not None and isinstance(zc_series, dict):
			_boxes_use = zc_series.get("probe_boxes")
			if _boxes_use is not None:
				try:
					_pt_assign = assign_probe_boxes(x, y, np.asarray(_boxes_use, dtype=float))
				except Exception:
					_pt_assign = None
		for i, (cx, cy) in enumerate(centers):
			z_probe_sel = None
			if _pt_assign is not None:
				mask_probe = _pt_assign == i
				if np.count_nonzero(mask_probe) >= min_probe:
					z_probe = z_raw[mask_probe]  # R3.1：原始点云 z（不经逐帧去趋势）
					z_probe_sel = float(np.mean(z_probe) if series_mode == "mean" else np.median(z_probe))
			else:
				for r in probe_r_arr:
					mask_probe = (np.abs(x - cx) <= r) & (np.abs(y - cy) <= r)
					if np.count_nonzero(mask_probe) < min_probe:
						continue
					z_probe = z_raw[mask_probe]  # R3.1：原始点云 z
					if series_mode == "mean":
						z_probe_sel = float(np.mean(z_probe))
					else:
						z_probe_sel = float(np.median(z_probe))
					break
			if z_probe_sel is not None and np.isfinite(z_probe_sel):
				# R3.11：主路径逐帧明细（盒内点数/z 均值/z std）
				fd_main = zc_series.setdefault("frame_detail", [])
				fd_main.append((t_now, i, int(len(z_probe)), float(np.mean(z_probe)), float(np.std(z_probe))))
				if len(fd_main) > 4000:
								del fd_main[: len(fd_main) - 4000]
				# R3.12b：盒级探针日志（帧总点数/盒心/各半径命中数——盒级残余损耗定位）
				try:
					import rospy as _rp
					_rc = [(float(_rr), int(np.count_nonzero((np.abs(x - cx) <= _rr) & (np.abs(y - cy) <= _rr)))) for _rr in probe_r_arr]
					_rp.loginfo_throttle(20.0, "[PROBECK] frame_pts=%d probe=%d cx=%.2f cy=%.2f r_counts=%s sel=%d", int(len(x)), int(i), float(cx), float(cy), _rc, int(len(z_probe)))
				except Exception:
					pass
				probe_series[i].append((t_now, z_probe_sel))
				probe_updated[i] = True
	else:
		# 稀疏帧：跳过逐探针循环，直接以全域 z 中值/均值作为探针 0 的样本
		_z_global = float(np.median(z_raw) if series_mode != "mean" else np.mean(z_raw))
		if probe_series and np.isfinite(_z_global):
			probe_series[0].append((t_now, _z_global))
			probe_updated[0] = True

	# 自动探针模式下，若当前帧全部探针失败（仅限非稀疏帧），沿用旧逻辑做一次线/全局兜底补样。
	if (not _grid_mode) and (not manual_probes) and (not _is_sparse) and probe_series and (not any(probe_updated)):
		z_line = None
		use_line = bool(zc_use_peak_line)
		if use_line and z.size >= 4:
			n_bins = max(4, min(48, int(np.sqrt(z.size))))
			min_count = max(3, int(0.01 * z.size))
			y_edges = None
			std_cols = np.array([])
			y_min, y_max = np.percentile(y, [1.0, 99.0])
			if (y_max - y_min) > 1e-6:
				y_edges = np.linspace(y_min, y_max, n_bins + 1)
				std_cols = np.full(n_bins, np.nan)
				for k in range(n_bins):
					mk = (y >= y_edges[k]) & (y < y_edges[k + 1] if k < n_bins - 1 else y <= y_edges[k + 1])
					if np.count_nonzero(mk) >= min_count:
						std_cols[k] = float(np.std(z[mk]))
			x_edges = None
			std_rows = np.array([])
			x_min, x_max = np.percentile(x, [1.0, 99.0])
			if (x_max - x_min) > 1e-6:
				x_edges = np.linspace(x_min, x_max, n_bins + 1)
				std_rows = np.full(n_bins, np.nan)
				for k in range(n_bins):
					mk = (x >= x_edges[k]) & (x < x_edges[k + 1] if k < n_bins - 1 else x <= x_edges[k + 1])
					if np.count_nonzero(mk) >= min_count:
						std_rows[k] = float(np.std(z[mk]))
			axis_sel = (zc_line_axis or "auto").lower()
			col_ok = std_cols.size > 0 and np.isfinite(std_cols).any()
			row_ok = std_rows.size > 0 and np.isfinite(std_rows).any()
			if axis_sel == "col" and col_ok:
				idx = int(np.nanargmax(std_cols))
				mask_sel = (y >= y_edges[idx]) & (y < y_edges[idx + 1] if idx < n_bins - 1 else y <= y_edges[idx + 1])
				z_line = z[mask_sel]
			elif axis_sel == "row" and row_ok:
				idx = int(np.nanargmax(std_rows))
				mask_sel = (x >= x_edges[idx]) & (x < x_edges[idx + 1] if idx < n_bins - 1 else x <= x_edges[idx + 1])
				z_line = z[mask_sel]
			elif col_ok or row_ok:
				col_peak = np.nanmax(std_cols) if col_ok else -np.inf
				row_peak = np.nanmax(std_rows) if row_ok else -np.inf
				if col_peak >= row_peak and col_ok:
					idx = int(np.nanargmax(std_cols))
					mask_sel = (y >= y_edges[idx]) & (y < y_edges[idx + 1] if idx < n_bins - 1 else y <= y_edges[idx + 1])
					z_line = z[mask_sel]
				elif row_ok:
					idx = int(np.nanargmax(std_rows))
					mask_sel = (x >= x_edges[idx]) & (x < x_edges[idx + 1] if idx < n_bins - 1 else x <= x_edges[idx + 1])
					z_line = z[mask_sel]
		if z_line is not None and z_line.size > 0 and np.isfinite(z_line).any():
			z_fallback = float(np.nanmean(z_line) if series_mode == "mean" else np.nanmedian(z_line))
		else:
			z_fallback = float(np.mean(z) if series_mode == "mean" else np.median(z))
		if np.isfinite(z_fallback):
			probe_series[0].append((t_now, z_fallback))

	# 滑窗截断后，选择样本数最多的探针序列用于后续零上跨与频谱分析。
	best_idx = -1
	best_count = 0
	for i, series in enumerate(probe_series):
		while series and series[0][0] < cut:
			series.popleft()
		count = len(series)
		if count > best_count:
			best_count = count
			best_idx = i
	best_x = float("nan")
	best_y = float("nan")
	if 0 <= best_idx < int(centers.shape[0]):
		best_x = float(centers[best_idx, 0])
		best_y = float(centers[best_idx, 1])

	if isinstance(zc_series, dict):
		zc_series["active_probe_idx"] = int(best_idx)
		zc_series["active_probe_samples"] = int(best_count)
		zc_series["active_probe_x"] = float(best_x)
		zc_series["active_probe_y"] = float(best_y)

	# 至少需要若干样本，再逐探针计算指标并融合。
	if best_idx < 0 or best_count < 8:
		if isinstance(zc_series, dict):
			zc_series["valid_probe_count"] = 0
			zc_series["active_probe_waves"] = 0
		return None

	# R6.14：至此帧累积（box_store.append_frame / 探针序列滑窗）已全部完成。
	# compute_metrics=False 时在此提前返回，只摘掉昂贵的逐探针指标计算，
	# **不影响**序列的积累速率（曾经把整个函数节流，导致探针序列采样率
	# 降到 1/3、ZC 真出现偏差）。
	if not compute_metrics:
		return None

	base_min_waves = max(1, int(zc_min_waves))
	probe_spec_on = bool(zc_probe_spec_enable)
	probe_metrics_all = []
	spec_series_cache = []  # (idx, t_arr, z_arr)：供多探针汇总谱复用，避免二次抽取
	# R6.14：探针序列在本轮只对 (t,z) 元组做一次 numpy 转换，
	# 后续逐探针指标 / 集合谱 / 4σ / SIG / 探针阵向全部复用这批数组
	# （原先各自转换 5 遍，每遍 120 探针 × ~3000 样本的纯 Python 解包）。
	# 门槛取 8 样本（最宽松的使用者），下游函数自己按需再做尺寸判断。
	_probe_arrays = []
	for _s in probe_series:
		if _s is None or len(_s) < 8:
			_probe_arrays.append(None)
			continue
		_probe_arrays.append(_as_tz_pair(_s))
	for i, _parr in enumerate(_probe_arrays):
		if _parr is None:
			continue
		t_arr, z_arr = _parr
		metrics = _compute_probe_metrics(
			t_arr,
			z_arr,
			zc_min_period,
			zc_max_period,
			zc_smooth_window,
			zc_tp_mean_coeff,
			compute_spectrum=probe_spec_on,
			zc_smooth_window_sec=zc_smooth_window_sec,
			zc_extrema_interp_enable=zc_extrema_interp_enable,
			zc_smooth_max_support_frac=zc_smooth_max_support_frac,
		)
		if metrics is None:
			continue
		spec_series_cache.append((int(i), t_arr, z_arr))
		hs_h13, tp, hm0_spec, n_waves, tp_spec, tm_mean = metrics
		probe_metrics_all.append(
			{
				"idx": int(i),
				"samples": int(len(series)),
				"n_waves": int(n_waves),
				"hs_h13": float(hs_h13),
				"tp": float(tp),
				"tp_spec": float(tp_spec),
				"hm0_spec": float(hm0_spec),
				"tm": float(tm_mean),
			}
		)

	if not probe_metrics_all:
		if isinstance(zc_series, dict):
			zc_series["valid_probe_count"] = 0
			zc_series["active_probe_waves"] = 0
		return None

	if bool(zc_min_waves_adaptive):
		min_waves = _adaptive_min_waves(base_min_waves, win, probe_metrics_all)
	else:
		min_waves = base_min_waves

	# R4.1：去掉 min_waves 过滤（门 C 去限制）——6×6 稀疏采样（36 点/帧、
	# 每圆 1~3 点）下有效波密度仅为满窗假设的 38%，自适应 min_waves(19~21)
	# 永真阻断 params_zc/params_hs_ts/probe_dir 三路发布（ZCGATE 实证）。
	# 低波数探针的稳健性由融合层（中值/截尾均值）承担；min_waves 保留为诊断量。
	probe_metrics = list(probe_metrics_all)
	if not probe_metrics:
		if isinstance(zc_series, dict):
			zc_series["valid_probe_count"] = 0
			zc_series["active_probe_waves"] = 0
			zc_series["min_waves_base"] = int(base_min_waves)
			zc_series["min_waves_required"] = int(min_waves)
			zc_series["min_waves_adaptive"] = bool(zc_min_waves_adaptive)
		return None

	probe_metrics.sort(key=lambda item: item["samples"], reverse=True)
	repr_metric = probe_metrics[0]
	best_idx = int(repr_metric["idx"])
	best_count = int(repr_metric["samples"])
	best_x = float(centers[best_idx, 0]) if 0 <= best_idx < int(centers.shape[0]) else float("nan")
	best_y = float(centers[best_idx, 1]) if 0 <= best_idx < int(centers.shape[0]) else float("nan")

	if isinstance(zc_series, dict):
		zc_series["active_probe_idx"] = int(best_idx)
		zc_series["active_probe_samples"] = int(best_count)
		zc_series["active_probe_x"] = float(best_x)
		zc_series["active_probe_y"] = float(best_y)
		zc_series["active_probe_waves"] = int(repr_metric["n_waves"])
		zc_series["valid_probe_count"] = int(len(probe_metrics))
		zc_series["min_waves_base"] = int(base_min_waves)
		zc_series["min_waves_required"] = int(min_waves)
		zc_series["min_waves_adaptive"] = bool(zc_min_waves_adaptive)

	fusion_mode = str(zc_fusion_mode or "adaptive").lower()
	trim_ratio = float(zc_trim_ratio)
	hs_h13_base = float("nan")
	hm0_base = float("nan")
	hs_env_alpha = 0.0
	upper_env_h13 = float("nan")
	upper_env_hm0 = float("nan")
	h_env_mode = "base"
	hs_sorted = [float("nan")] * 5
	hm0_sorted = [float("nan")] * 5
	# _probe_arrays 已在逐探针指标段之前构建。
	# 集合谱提前计算：既作为 Hm0/Tp 主口径，也在逐探针谱缺失时充当海况门限
	_hm0_ens = float("nan")
	_tp_ens = float("nan")
	_n_ens = 0
	if zc_ensemble_enable:
		try:
			from wave_reconstruction_method_probe_grid import _probe_spectrum as _ens_spec_fn
			_ens = _ens_spec_fn(_probe_arrays, zc_min_period, zc_max_period)
		except Exception:
			_ens = None
		if _ens is not None:
			_hm0_ens = float(_ens[0])
			_tp_ens = float(_ens[1])
			_n_ens = int(_ens[2])
			# ── R6.29：把集合谱完整结果缓存起来，供 probe_grid（pg 口径）复用 ──
			# 动机：`pg_tp_spec_s` 与 `zc_tp_spec_s` 此前各调一次
			# `_probe_spectrum()` 且输入是**同一份** probe_series、参数也相同，
			# 唯一差别是调用时刻（zc 1 Hz / pg 20 s 节流）⇒ 两者 95% 完全相等、
			# 5% 因 span 抖动导致频率网格变化而挪格（最大差 16.7 s）。
			# 那是纯粹的重算浪费 + 网格抖动伪差，不是两个独立口径。
			# 现改为：zc 算一次并存缓存，pg 直接读（zc 1 Hz ⇒ pg 读到的 ≤1 s 新鲜）。
			if isinstance(zc_series, dict):
				import time as _time_mod
				zc_series["ensemble_spec"] = {
					# wall clock：pg 侧用同一个进程的 wall clock 做新鲜度比较，
					# 不依赖探针时间戳（后者可能是空/None，取值易崩）。
					"t": float(_time_mod.time()),
					"hm0": float(_hm0_ens),
					"tp": float(_tp_ens),
					"n_probes": int(_n_ens),
					"freqs": _ens[3] if len(_ens) > 3 else None,
					"S": _ens[4] if len(_ens) > 4 else None,
				}

	# R6.14：探针序列只转换成数组一次，供 4σ 与 SIG 共用（原先各自转换一遍）。
	# _probe_arrays 已在集合谱前构建完成。
	_hs_ts = float("nan")
	_sigma_ts = float("nan")
	_n_ts = 0
	_hs_tdsig = float("nan")
	_a_tdsig = float("nan")
	_sigma_tdsig = float("nan")
	_n_tdsig = 0
	_span_tdsig = float("nan")
	_nsamp_tdsig = 0
	if (zc_hs_ts_enable or zc_hs_tdsig_enable) and probe_series:
		try:
			from wave_reconstruction_method_probe_grid import (
				time_series_sigma_and_sig as _ss_fn)
			_ss = _ss_fn(_probe_arrays, zc_hs_ts_min_span_sec,
						 zc_hs_tdsig_top_frac, zc_hs_ts_detrend)
		except Exception:
			_ss = None
		if _ss is not None:
			_hs4, _sig_med, _hs_td, _a_sig, _sig_pool, _n_pr, _span_med, _n_samp = _ss
			if zc_hs_ts_enable:
				_hs_ts = float(_hs4)
				_sigma_ts = float(_sig_med)
				_n_ts = int(_n_pr)
			if zc_hs_tdsig_enable:
				_hs_tdsig = float(_hs_td)
				_a_tdsig = float(_a_sig)
				_sigma_tdsig = float(_sig_pool)
				_n_tdsig = int(_n_pr)
				_span_tdsig = float(_span_med)
				_nsamp_tdsig = int(_n_samp)
	if fusion_mode in ("adaptive", "auto"):
		hs_h13_fused, hm0_fused, hs_fusion_mode_used, hs_rel_spread = _adaptive_fuse_height_metrics(
			probe_metrics,
			trim_ratio,
		)
		_, t_p_fused, t_p_spec_fused, _, n_waves_fused, tp_fusion_mode_used, rel_spread = _adaptive_fuse_probe_metrics(
			probe_metrics,
			trim_ratio,
		)
		fusion_mode_used = f"h:{hs_fusion_mode_used}|tp:{tp_fusion_mode_used}"
	else:
		fusion_mode_used = fusion_mode
		rel_spread = float("nan")
		hs_h13_fused = _fuse_values([m["hs_h13"] for m in probe_metrics], fusion_mode, trim_ratio)
		t_p_fused = _fuse_values([m["tp"] for m in probe_metrics], fusion_mode, trim_ratio)
		t_p_spec_fused = _fuse_values([m.get("tp_spec", m["tp"]) for m in probe_metrics], fusion_mode, trim_ratio)
		hm0_fused = _fuse_values([m["hm0_spec"] for m in probe_metrics], fusion_mode, trim_ratio)
		n_waves_fused = _fuse_values([float(m["n_waves"]) for m in probe_metrics], "median", 0.0)
	if hs_h13_fused is None or t_p_fused is None or n_waves_fused is None:
		return None
	if probe_spec_on:
		if hm0_fused is None or t_p_spec_fused is None:
			return None
	else:
		# A 链瘦身：逐探针谱量缺失，H/Tp 用时域量，Tp_spec 先以 Tp_zc 占位（稍后由多探针汇总谱/集合谱覆盖）
		hm0_fused = float("nan")
		if t_p_spec_fused is None:
			t_p_spec_fused = float(t_p_fused)
	hs_h13_base = float(hs_h13_fused)
	hm0_base = float(hm0_fused)
	hs_h13_fused, hm0_fused, h_env_mode, hs_env_alpha, upper_env_h13, upper_env_hm0, hs_sorted, hm0_sorted = _apply_high_sea_height_envelope(
		probe_metrics,
		float(hs_h13_fused),
		float(hm0_fused),
		bool(zc_h_upper_env_enable),
		float(zc_h_upper_env_hm0_thresh),
		float(zc_h_upper_env_hm0_severe_thresh),
		float(zc_h_upper_env_top_ratio),
		float(zc_h_upper_env_blend_high),
		float(zc_h_upper_env_blend_severe),
		gate_hm0=(_hm0_ens if not probe_spec_on else None),
	)

	reference_tp_spec = float("nan")
	if isinstance(zc_series, dict):
		tp_hist = zc_series.get("tp_spec_history")
		if isinstance(tp_hist, deque) and len(tp_hist) > 0:
			hist_arr = np.asarray(list(tp_hist), dtype=float)
			hist_arr = hist_arr[np.isfinite(hist_arr) & (hist_arr > 0.0)]
			if hist_arr.size > 0:
				reference_tp_spec = float(np.median(hist_arr))
	_keep_idx = {int(m["idx"]) for m in probe_metrics}
	multi_probe_spec = [(ta, za) for (i, ta, za) in spec_series_cache if i in _keep_idx]
	t_p_spec_multi = _spectral_peak_period_multi(
		multi_probe_spec,
		zc_min_period,
		zc_max_period,
		reference_period=reference_tp_spec if np.isfinite(reference_tp_spec) else None,
	)
	if t_p_spec_multi is not None and np.isfinite(t_p_spec_multi):
		t_p_spec_fused = float(t_p_spec_multi)

	# 集合波浪谱融入：全部探针×全部段平均谱直接给出 Hm0/Tp（谱域集合优于逐探针再融合）；
	# 高海况包络修正系数（包络后/包络前）按比例传递到集合谱 Hm0。
	# A 链瘦身（probe_spec_on=False）时逐探针 Hm0 不可用，改用 H1/3 的包络比传递高浪保护。
	if np.isfinite(_hm0_ens) and float(_hm0_ens) > 0.0:
		if probe_spec_on and np.isfinite(hm0_base) and float(hm0_base) > 1e-9:
			_env_ratio = float(hm0_fused) / float(hm0_base)
		elif np.isfinite(hs_h13_base) and float(hs_h13_base) > 1e-9:
			_env_ratio = float(hs_h13_fused) / float(hs_h13_base)
		else:
			_env_ratio = 1.0
		hm0_fused = float(_hm0_ens) * float(_env_ratio)
		if np.isfinite(_tp_ens) and float(_tp_ens) > 0.0:
			t_p_spec_fused = float(_tp_ens)
		if isinstance(zc_series, dict):
			zc_series["ensemble_hm0_raw"] = float(_hm0_ens)
			zc_series["ensemble_tp"] = float(_tp_ens)
			zc_series["ensemble_probes"] = int(_n_ens)

	hs_pub = float(hs_h13_fused)
	# 关闭时置 NaN，且不写入中值历史（避免污染，便于开回时立即恢复）
	hm0_pub = float(hm0_fused) if zc_hm0_enable else float("nan")
	if isinstance(zc_series, dict):
		hs_hist = zc_series.get("hs_h13_history")
		if not isinstance(hs_hist, deque):
			hs_hist = deque()
			zc_series["hs_h13_history"] = hs_hist
		hm0_hist = zc_series.get("hm0_history")
		if not isinstance(hm0_hist, deque):
			hm0_hist = deque()
			zc_series["hm0_history"] = hm0_hist
		hs_pub = _update_running_median(hs_hist, hs_pub, zc_hs_median_window)
		if zc_hm0_enable:
			hm0_pub = _update_running_median(hm0_hist, hm0_pub, zc_hs_median_window)
		zc_series["fused_h13"] = float(hs_pub)
		zc_series["fused_hm0"] = float(hm0_pub)
		zc_series["fused_tp_zc"] = float(t_p_fused)
		zc_series["fused_tp_spec"] = float(t_p_spec_fused)
		# 探针阵列测向：正交基线 C-E / C-N 带通互相关时滞，θ=atan2(τy/Δy, τx/Δx)
		if zc_probe_dir_enable:
			last_dir_t = float(zc_series.get("probe_dir_last_t", 0.0))
			if t_now - last_dir_t >= max(1.0, float(zc_probe_dir_period)):
				zc_series["probe_dir_last_t"] = float(t_now)
				try:
					# 周期回退：zc_probe_spec_enable=false 时 Tp_spec 为 NaN（R3.1 修复），
					# 依次回退 Tp_zc（时域上跨零点）→ 8.0s 常数，保证测向不被饿死
					_tp_for_dir = float(t_p_spec_fused) if (np.isfinite(t_p_spec_fused) and t_p_spec_fused > 0.5) else (
						float(t_p_fused) if (np.isfinite(t_p_fused) and t_p_fused > 0.5) else 8.0)
					_pdir_diag = {}
					dir_result = _estimate_probe_array_direction(
						_probe_arrays, centers, _tp_for_dir,
						min_span_sec=float(zc_probe_dir_min_span_sec),
						min_corr=float(zc_probe_dir_min_corr),
						diag=_pdir_diag)
				except Exception:
					dir_result = None
					_pdir_diag = {"reason": "exception"}
				try:
					import rospy as _rpd
					if dir_result is None:
						_rpd.logwarn_throttle(
							20.0,
							"[probe_dir] 无解 reason=%s tp=%.2f n_probe=%s dx=%s dy=%s "
							"x_cand=%s y_cand=%s max_base=%s corr=(%s,%s) ov=(%s,%s)",
							str(_pdir_diag.get("reason", "?")), float(_tp_for_dir),
							_pdir_diag.get("n_probe", -1), _pdir_diag.get("d_x", -1),
							_pdir_diag.get("d_y", -1), _pdir_diag.get("n_xcand", -1),
							_pdir_diag.get("n_ycand", -1),
							_pdir_diag.get("max_baseline_m", -1),
							_pdir_diag.get("corr_x", -1), _pdir_diag.get("corr_y", -1),
							_pdir_diag.get("pair_overlap_x", -1),
							_pdir_diag.get("pair_overlap_y", -1))
					else:
						_rpd.loginfo_throttle(
							20.0,
							"[probe_dir] 有解 dir=%.1f° dx=%.2f dy=%.2f corr=(%.2f,%.2f)",
							float(dir_result[0]), float(dir_result[5]),
							float(dir_result[6]), float(dir_result[3]),
							float(dir_result[4]))
				except Exception:
					pass
				if dir_result is not None:
					_dir_deg, _tau_x, _tau_y, _cx, _cy, _dx, _dy = dir_result
					zc_series["probe_dir_deg"] = float(_dir_deg)
					zc_series["probe_dir_tau_x"] = float(_tau_x)
					zc_series["probe_dir_tau_y"] = float(_tau_y)
					zc_series["probe_dir_corr_x"] = float(_cx)
					zc_series["probe_dir_corr_y"] = float(_cy)
					zc_series["probe_dir_baseline_x"] = float(_dx)
					zc_series["probe_dir_baseline_y"] = float(_dy)
					if pub_probe_dir is not None:
						msg_dir = Float32MultiArray()
						msg_dir.layout.dim = [
							MultiArrayDimension(
								label="dir_deg,tau_x_s,tau_y_s,corr_x,corr_y,baseline_x_m,baseline_y_m",
								size=7,
								stride=7,
							)
						]
						msg_dir.data = [
							float(_dir_deg),
							float(_tau_x),
							float(_tau_y),
							float(_cx),
							float(_cy),
							float(_dx),
							float(_dy),
						]
						pub_probe_dir.publish(msg_dir)
		zc_series["fused_tp_spec_multi"] = float(t_p_spec_multi) if (t_p_spec_multi is not None and np.isfinite(t_p_spec_multi)) else float("nan")
		tp_hist = zc_series.get("tp_spec_history")
		if not isinstance(tp_hist, deque):
			tp_hist = deque()
			zc_series["tp_spec_history"] = tp_hist
		t_p_hist_val = float(t_p_spec_fused)
		if np.isfinite(t_p_hist_val) and t_p_hist_val > 0.0:
			tp_hist.append(t_p_hist_val)
			while len(tp_hist) > 9:
				tp_hist.popleft()
			hist_arr = np.asarray(list(tp_hist), dtype=float)
			hist_arr = hist_arr[np.isfinite(hist_arr) & (hist_arr > 0.0)]
			zc_series["tp_spec_reference"] = float(np.median(hist_arr)) if hist_arr.size > 0 else float("nan")
		zc_series["fusion_mode_used"] = str(fusion_mode_used)
		zc_series["fusion_rel_spread"] = float(rel_spread)
		zc_series["fusion_h_rel_spread"] = float(hs_rel_spread) if fusion_mode in ("adaptive", "auto") else float("nan")
		zc_series["height_fuse_base_h13"] = float(hs_h13_base)
		zc_series["height_fuse_base_hm0"] = float(hm0_base)
		zc_series["height_fuse_upper_h13"] = float(upper_env_h13) if upper_env_h13 is not None and np.isfinite(upper_env_h13) else float("nan")
		zc_series["height_fuse_upper_hm0"] = float(upper_env_hm0) if upper_env_hm0 is not None and np.isfinite(upper_env_hm0) else float("nan")
		zc_series["height_fuse_alpha"] = float(hs_env_alpha)
		zc_series["height_fuse_mode"] = str(h_env_mode)
		zc_series["probe_h13_sorted"] = list(hs_sorted)
		zc_series["probe_hm0_sorted"] = list(hm0_sorted)
		# 零上跨平均周期：全探针中值融合（不带系数）
		zc_series["fused_tm_zc"] = _fuse_values(
			[m.get("tm", float("nan")) for m in probe_metrics], "median", 0.0
		)
	# 发布
	if publish:
		msg = Float32MultiArray()
		msg.layout.dim = [
			MultiArrayDimension(
				label="Hs_h13_m,Tp_spec_s,Hm0_spec_m,n_waves,valid_probes,Tm_zc_s",
				size=6,
				stride=6,
			)
		]
		msg.data = [
			float(hs_pub),
			float(t_p_spec_fused),
			float(hm0_pub),
			float(int(round(n_waves_fused))),
			float(len(probe_metrics)),
			float(zc_series.get("fused_tm_zc", float("nan"))) if isinstance(zc_series, dict) else float("nan"),
		]
		pub_params_zc.publish(msg)
		# 时间序列法：Hs = 4σ（σ 为探针 η(t) 的逐探针时间标准差中值）
		if pub_params_hs_ts is not None and np.isfinite(_hs_ts):
			msg_ts = Float32MultiArray()
			msg_ts.layout.dim = [
				MultiArrayDimension(label="Hs_4sigma_ts_m,sigma_ts_m,n_probes,span_sec", size=4, stride=4)
			]
			msg_ts.data = [float(_hs_ts), float(_sigma_ts), float(_n_ts), float(zc_window_sec)]
			pub_params_hs_ts.publish(msg_ts)
		# 时域 SIG（本质解法，替代旧的"单帧空间 SIG + 经验/反卷积系数"）：
		# 幅值上尾口径 + 半正态解析换算，时间维完整 ⇒ 不依赖拟合域尺寸。
		if pub_params_hs_tdsig is not None and np.isfinite(_hs_tdsig):
			msg_td = Float32MultiArray()
			msg_td.layout.dim = [
				MultiArrayDimension(
					label="Hs_tdsig_m,A_sig_m,sigma_m,n_probes,span_sec,n_samples",
					size=6, stride=6,
				)
			]
			msg_td.data = [
				float(_hs_tdsig), float(_a_tdsig), float(_sigma_tdsig),
				float(_n_tdsig), float(_span_tdsig), float(_nsamp_tdsig),
			]
			pub_params_hs_tdsig.publish(msg_td)
		# 零上跨口径修正：H1/3 本征地偏低（有限条等能量谱线 ⇒ 逐波波高分布比
		# Rayleigh 集中 ⇒ top-1/3 均值/4σ < 1）。除以解析标定的 c_int 即还原。
		if pub_params_hs_zc_cal is not None and np.isfinite(hs_pub):
			from wave_reconstruction_method_probe_grid import zc_h13_intrinsic_factor
			# c_int 随海况单调变化（Hs 越小相对带宽越大 ⇒ 越偏离 Rayleigh），
			# 故优先按当前海况查表；zc_h13_c_int > 0 时用常数覆盖（复现/换谱形用）。
			_hs_for_c = float(hm0_fused) if np.isfinite(hm0_fused) else float("nan")
			if not np.isfinite(_hs_for_c) or _hs_for_c <= 0.0:
				_hs_for_c = float(_hs_ts) if np.isfinite(_hs_ts) else float("nan")
			_c_int = float(zc_h13_c_int) if 0.0 < float(zc_h13_c_int) <= 1.0 \
				else zc_h13_intrinsic_factor(_hs_for_c)
			msg_c = Float32MultiArray()
			msg_c.layout.dim = [
				MultiArrayDimension(
					label="Hs_h13_cal_m,Hs_h13_raw_m,c_int,Hs_4sigma_ts_m,n_waves",
					size=5, stride=5,
				)
			]
			msg_c.data = [
				float(hs_pub) / _c_int, float(hs_pub), _c_int,
				float(_hs_ts) if np.isfinite(_hs_ts) else float("nan"),
				float(int(round(n_waves_fused))),
			]
			pub_params_hs_zc_cal.publish(msg_c)
	return float(hs_pub), float(t_p_spec_fused)
