"""全域探针网格 + 多探针集合波浪谱。

将拟合域按分位边界划分为 nx×ny 网格，每个网格单元是一个虚拟探针（中心 + 半径盒聚合），
逐帧记录各探针波面样本形成时间序列；周期性把全部有效探针的单边功率谱平均得到
集合波浪谱 S(f)，由谱矩得有义波高 Hm0 = 4√m0、谱峰周期 Tp = 1/argmax S(f)。
"""

from collections import deque
from typing import Optional, Tuple

import numpy as np
import math

# 深水重力加速度（孔径反卷积按 λ = g/(2πf²) 换算）
G = 9.81

def sinc(x):
	return 1.0 if abs(x) < 1e-12 else math.sin(x) / x


def aperture_deconv_factor(
	freqs: np.ndarray,
	S: np.ndarray,
	length_x: float,
	length_y: float,
	theta_deg: float,
	f_min: float = 0.01,
	f_max: float = 2.0,
) -> Optional[float]:
	"""有限孔径空间方差抑制的反卷积因子 k_ap（= σ_meas / σ_true）。

	"单帧空间类"估计量（对一帧点云求方差/RMS）在有限孔径下会**几何性地**低估
	波面方差：矩形窗 Lx×Ly 内对沿 θ 传播的平面波取空间平均，窗均值的方差占真
	方差比为 sinc²(πLx cosθ/λ)·sinc²(πLy sinθ/λ)，故

	    σ_meas² = σ_true² · Σ_i w_i [1 − sinc²(πLx cosθ/λ_i)·sinc²(πLy sinθ/λ_i)]

	（w_i 为各分量能量占比，深水 λ_i = g/(2πf_i²)）。k_ap 即该和的平方根。

	估计量除以 k_ap 得孔径无偏值。实测（第 2.6 轮 63 格）：空间 4σ 误差
	中位 −41.8 % → +1.2 %，SIG 中位 −57.2 % → +0.8 %。

	返回 None 表示谱/参数不可用。k_ap ∈ (0,1]。
	"""
	if freqs is None or S is None:
		return None
	freqs = np.asarray(freqs, dtype=float)
	S = np.asarray(S, dtype=float)
	if freqs.size != S.size or freqs.size < 4:
		return None
	Lx = float(length_x)
	Ly = float(length_y)
	if not (np.isfinite(Lx) and np.isfinite(Ly)) or Lx <= 0.0 or Ly <= 0.0:
		return None
	m = (freqs >= float(f_min)) & (freqs <= float(f_max)) & (S > 0.0) & np.isfinite(S)
	if int(np.count_nonzero(m)) < 4:
		return None
	f = freqs[m]
	s = S[m]
	df = float(f[1] - f[0]) if f.size > 1 else 1.0
	e = s * df
	e_sum = float(e.sum())
	if e_sum <= 0.0:
		return None
	lam = G / (2.0 * math.pi * f ** 2)
	th = math.radians(float(theta_deg))
	cx = math.cos(th)
	cy = math.sin(th)
	# 掠射分量（θ→0/90°）单轴因子退化为 1，乘积式自动处理
	sx = np.array([sinc(math.pi * Lx * cx / v) for v in lam])
	sy = np.array([sinc(math.pi * Ly * cy / v) for v in lam])
	sup = 1.0 - sx ** 2 * sy ** 2
	k2 = float((e * sup).sum() / e_sum)
	return float(math.sqrt(max(k2, 1e-9)))


def zc_h13_intrinsic_factor(hs: Optional[float] = None) -> float:
	"""零上跨 H1/3 口径的本征系数 c_int = H1/3 / (4σ)。

	对**理想窄带高斯**过程 c_int = 1（逐波波高服从 Rayleigh ⇒ top-1/3 均值 = 4σ，
	且 trough-to-crest 与包络一致）。但生成端是有限条**等能量谱线**的叠加（非高斯、
	时间序列"尖峰"），逐波波高的分布比 Rayleigh 更集中 ⇒ top-1/3 均值相对 4σ
	系统性偏低。

	**c_int 随海况单调上升**：Hs 越小 ⇒ Tp = 5.1√Hs 越短 ⇒ 在固定绝对频带内
	相对带宽越大 ⇒ 分布偏离 Rayleigh 越远 ⇒ c_int 越低。第 2.6 轮 63 格实测
	（H1/3 ÷ 同序列 4σ_ts'，去掉高海况包络修正的影响后）：

	    Hs=0.5 → 0.826   Hs=1.0 → 0.859   Hs=2.0 → 0.909
	    Hs=3.0 → 0.919   Hs=4.0 → 0.941

	组内（同 Hs 不同方向/域尺寸）std 仅 0.013~0.025，而全体 std 0.043 ⇒ **Hs 是
	主要自变量**，故按 Hs 分段线性插值（超出范围取端点）。
	实装后 ZC H1/3 的 |误差| 中位由 10.64 % → 2.5 %（≤5 % 占 67 %）。

	★ 本表在**本轮谱型**（Ochi-Hubble λ=(1.5,3.0)、Tp2/Tp1=2、w2=0.35、
	N=10 等能量）下标定；换谱形/换频带需重新标定。若追求不依赖标定的精度，
	应直接采用同序列 4σ 口径（`Hs_4sigma_ts`，|误差| 中位 1.7 %，无需常数）。
	"""
	if hs is None or not np.isfinite(float(hs)) or float(hs) <= 0.0:
		return 0.915
	pts = _ZC_H13_C_INT_TABLE
	x = float(hs)
	if x <= pts[0][0]:
		return pts[0][1]
	if x >= pts[-1][0]:
		return pts[-1][1]
	for (x0, y0), (x1, y1) in zip(pts[:-1], pts[1:]):
		if x0 <= x <= x1:
			w = (x - x0) / (x1 - x0)
			return y0 + w * (y1 - y0)
	return 0.915


# Hs → c_int 标定表（见 zc_h13_intrinsic_factor 说明）
_ZC_H13_C_INT_TABLE = (
	(0.5, 0.826), (1.0, 0.859), (2.0, 0.909), (3.0, 0.919), (4.0, 0.941),
)


def build_grid_centers(x: np.ndarray, y: np.ndarray, nx: int, ny: int) -> np.ndarray:
	"""按 x/y 分位边界划分网格，返回各单元中心 (N,2)。"""
	nx = max(1, int(nx))
	ny = max(1, int(ny))
	x_edges = np.quantile(x, np.linspace(0.0, 1.0, nx + 1))
	y_edges = np.quantile(y, np.linspace(0.0, 1.0, ny + 1))
	cx = 0.5 * (x_edges[:-1] + x_edges[1:])
	cy = 0.5 * (y_edges[:-1] + y_edges[1:])
	gx, gy = np.meshgrid(cx, cy, indexing="ij")
	return np.column_stack((gx.ravel(), gy.ravel()))


def build_probe_partition(x: np.ndarray, y: np.ndarray, nx: int, ny: int):
	"""kd-tree 等 count 分区：点云递归沿长轴中位数切分，直到 nx*ny 个叶子。

	叶子矩形互不重叠、并集覆盖点云包围盒，自动适应任意（含不规则）点云区域。
	返回 (centers (N,2) 叶内均值位置, boxes (N,4)=[xmin,xmax,ymin,ymax])。
	"""
	rects = [(float(x.min()), float(x.max()), float(y.min()), float(y.max()),
			np.arange(x.size))]
	while len(rects) < max(1, int(nx) * int(ny)):
		sizes = [r[4].size for r in rects]
		idx = int(np.argmax(sizes))
		xmin, xmax, ymin, ymax, ids = rects.pop(idx)
		if ids.size < 2:
			rects.insert(idx, (xmin, xmax, ymin, ymax, ids))
			break
		w, h = xmax - xmin, ymax - ymin
		along_x = w >= h
		coord = x[ids] if along_x else y[ids]
		med = float(np.median(coord))
		if along_x:
			lo_ids = ids[coord <= med]
			hi_ids = ids[coord > med]
			lo = (xmin, med, ymin, ymax, lo_ids)
			hi = (med, xmax, ymin, ymax, hi_ids)
		else:
			lo_ids = ids[coord <= med]
			hi_ids = ids[coord > med]
			lo = (xmin, xmax, ymin, med, lo_ids)
			hi = (xmin, xmax, med, ymax, hi_ids)
		if lo_ids.size == 0 or hi_ids.size == 0:
			rects.insert(idx, (xmin, xmax, ymin, ymax, ids))
			break
		rects.insert(idx, hi)
		rects.insert(idx, lo)
	rects.sort(key=lambda r: (round(r[2], 3), round(r[0], 3)))
	centers = np.array([[float(x[r[4]].mean()), float(y[r[4]].mean())] for r in rects])
	boxes = np.array([[r[0], r[1], r[2], r[3]] for r in rects])
	return centers, boxes


def assign_probe_boxes(px: np.ndarray, py: np.ndarray, boxes: np.ndarray):
	"""每点返回其所属盒 idx（首个含它的矩形）；未落入任何盒 → -1。"""
	px = np.asarray(px)
	py = np.asarray(py)
	assign = np.full(px.size, -1, dtype=int)
	for bi in range(boxes.shape[0]):
		m = assign < 0
		if not m.any():
			break
		hit = (m & (px >= boxes[bi, 0]) & (px <= boxes[bi, 1])
				& (py >= boxes[bi, 2]) & (py <= boxes[bi, 3]))
		assign[hit] = bi
	return assign


def _probe_spectrum(
	series_list,
	min_period: float,
	max_period: float,
	seg_sec: float = 295.0,
	overlap: float = 0.5,
) -> Optional[Tuple[float, float, int, np.ndarray, np.ndarray]]:
	"""多探针集合谱：固定段长 Hann 周期图在全部探针×全部段上平均 → (Hm0, Tp, n_used, freqs, S)。

	R3.8 采纳：段长 120→300 s（df 1/120→1/300，与 lse_spectrum 同分辨率，双峰互泄
	减弱）+ 50% 重叠（段数增加，谱方差下降）。
	R3.11 修正：seg_sec 300→295。zc 滑窗恰为 300 s 截断，span∈(300-dt, 300] 严格
	小于 300（t0==cut 浮点不可能），seg_sec=300 时 `span < seg_sec` 永真 → 永远
	return None（r39 起 probe_grid 0 行回归根因，此前被 ZC 崩溃掩盖）。295 留出
	≥ 帧间隔余量，df=1/295 与 1/300 口径差 <2%。"""
	seg_list = []
	dt_ref = None
	for series in series_list:
		if series is None or len(series) < 64:
			continue
		t_arr = np.array([t for t, _ in series], dtype=float)
		z_arr = np.array([z for _, z in series], dtype=float)
		if t_arr[-1] - t_arr[0] < seg_sec:
			continue
		d_med = float(np.median(np.diff(t_arr)))
		dt_ref = min(0.5, max(0.05, d_med))
		break

	if dt_ref is None:
		return None
	n_seg = max(64, int(round(seg_sec / dt_ref)))
	# 统一重采样到参考 dt（探针同帧率，通常一致；此处保证频率网格严格对齐）
	uniform = []
	for series in series_list:
		# 与上面的 dt 探测同一套准入条件：空/过短探针必须跳过，
		# 否则 t_arr[-1] 会 IndexError（原先无守卫，任一空探针即静默导致集合谱失效）
		if series is None or len(series) < 64:
			continue
		t_arr = np.array([t for t, _ in series], dtype=float)
		z_arr = np.array([z for _, z in series], dtype=float)
		if t_arr.size < 2 or t_arr[-1] - t_arr[0] < seg_sec:
			continue
		tg = np.arange(t_arr[0], t_arr[-1], dt_ref)
		zg = np.interp(tg, t_arr, z_arr)
		uniform.append(zg - float(np.mean(zg)))
	fs = 1.0 / dt_ref
	win = np.hanning(n_seg)
	win_sum_sq = float(np.sum(win ** 2))
	specs = []
	n_used = 0
	step = max(1, int(round(n_seg * (1.0 - float(overlap)))))  # R3.8：50% 重叠
	for zg in uniform:
		pos = 0
		while pos + n_seg <= zg.size:
			seg = zg[pos : pos + n_seg]
			zf = np.fft.rfft((seg - float(np.mean(seg))) * win)
			# 单边 PSD：S(f)=2|F|²/(fs·Σw²)，∫S df = 段内方差（Parseval 一致）
			specs.append(2.0 * np.abs(zf) ** 2 / (fs * win_sum_sq))
			pos += step
			n_used += 1
		if step >= n_seg:
			break  # 无重叠时每序列只取首段（与旧逻辑一致）
	if not specs:
		return None
	S = np.mean(np.vstack(specs), axis=0)
	freqs = np.fft.rfftfreq(n_seg, dt_ref)
	df = fs / float(n_seg)
	if df <= 0.0:
		return None
	# m0 全带积分；Tp 在有效波周期带内取峰
	m0 = float(np.sum(S) * df)
	if m0 <= 0.0:
		return None
	hm0 = 4.0 * float(np.sqrt(m0))
	f_lo = 1.0 / max(float(max_period), 1e-6)
	f_hi = 1.0 / max(float(min_period), 1e-6)
	band = np.where((freqs >= f_lo) & (freqs <= f_hi))[0]
	if band.size < 2:
		return hm0, float("nan"), n_used, freqs, S
	idx = int(band[np.argmax(S[band])])
	tp = 1.0 / max(freqs[idx], 1e-9)
	return hm0, float(tp), n_used, freqs, S


def spectral_peaks(
	freqs: np.ndarray,
	S: np.ndarray,
	min_period: float,
	max_period: float,
	n_peaks: int = 2,
	smooth: int = 3,
	merge_freq_ratio: float = 0.25,
) -> Optional[dict]:
	"""提取单边谱 S(f) 的主导谱峰，供双峰谱分别报告风浪峰 / 涌浪峰周期。

	单峰谱用 argmax 求 Tp；双峰谱下 argmax 只落在较高的那个峰（Ochi-Hubble 的
	窄涌浪峰常更高），会丢失另一个峰，故需显式找多峰：

	  带内 3 点滑动平均去毛刺 → 局部极大 → 真 prominence（到最近更高峰途中的谷底）
	  → 按 prominence 排序取前 n_peaks → 频率相近者合并 → 按频率**升序**返回。

	返回 dict：
	  peaks        [{freq, period, power, prominence, rel_power}, ...] 频率升序
	               ⇒ peaks[0] 是低频（长周期，涌浪峰），peaks[-1] 是高频（短周期，风浪峰）
	  n_peaks      实际峰数
	  valley_ratio 两峰间谷底 / 较矮峰（<0.8 视为双峰分离良好；单峰为 nan）
	  f_low/f_high 有效频带边界
	"""
	if freqs is None or S is None:
		return None
	freqs = np.asarray(freqs, dtype=float)
	S = np.asarray(S, dtype=float)
	if freqs.size != S.size or freqs.size < 8:
		return None
	f_lo = 1.0 / max(float(max_period), 1e-6)
	f_hi = 1.0 / max(float(min_period), 1e-6)
	band = np.flatnonzero((freqs >= f_lo) & (freqs <= f_hi))
	if band.size < 5:
		return None
	i_lo, i_hi = int(band[0]), int(band[-1])
	seg = S[i_lo : i_hi + 1]
	seg_f = freqs[i_lo : i_hi + 1]

	k = max(1, int(smooth))
	if k > 1 and seg.size > k:
		seg_s = np.convolve(seg, np.ones(k, dtype=float) / float(k), mode="same")
	else:
		seg_s = seg

	cand = [
		i
		for i in range(1, seg_s.size - 1)
		if np.isfinite(seg_s[i])
		and seg_s[i] > 0.0
		and seg_s[i] >= float(seg_s[i - 1])
		and seg_s[i] >= float(seg_s[i + 1])
	]
	if not cand:
		cand = [int(np.argmax(seg_s))]

	peaks = []
	for i in cand:
		# 真 prominence：向两侧扩展，遇到比本峰更高的点即停，取沿途谷底作为"关键鞍点"
		left_min = float(seg[i])
		for j in range(i - 1, -1, -1):
			left_min = min(left_min, float(seg[j]))
			if float(seg[j]) > float(seg[i]):
				break
		right_min = float(seg[i])
		for j in range(i + 1, seg.size):
			right_min = min(right_min, float(seg[j]))
			if float(seg[j]) > float(seg[i]):
				break
		f0 = float(seg_f[i])
		peaks.append(
			{
				"idx": int(i),
				"freq": f0,
				"period": float(1.0 / f0) if f0 > 0.0 else float("nan"),
				"power": float(seg[i]),
				"prominence": float(max(0.0, float(seg[i]) - max(left_min, right_min))),
			}
		)

	peaks.sort(key=lambda d: d["prominence"], reverse=True)
	kept = []
	for p in peaks:
		if any(
			abs(p["freq"] - q["freq"]) <= merge_freq_ratio * max(abs(p["freq"]), abs(q["freq"]))
			for q in kept
		):
			continue
		kept.append(p)
		if len(kept) >= max(1, int(n_peaks)):
			break
	kept.sort(key=lambda d: d["freq"])

	pmax = max(d["power"] for d in kept)
	for d in kept:
		d["rel_power"] = d["power"] / pmax if pmax > 0.0 else float("nan")

	valley_ratio = float("nan")
	if len(kept) >= 2:
		a, b = int(kept[0]["idx"]), int(kept[-1]["idx"])
		if b > a:
			taller = min(kept[0]["power"], kept[-1]["power"])
			if taller > 0.0:
				valley_ratio = float(np.min(seg[a : b + 1])) / taller
	return {
		"peaks": kept,
		"n_peaks": len(kept),
		"valley_ratio": valley_ratio,
		"f_low": f_lo,
		"f_high": f_hi,
	}


def band_peaks(
	freqs: np.ndarray,
	S: np.ndarray,
	min_period: float,
	max_period: float,
	split_period: Optional[float] = None,
) -> Optional[dict]:
	"""把谱按分带界切为低频（涌浪）与高频（风浪）两个子带，各自取峰周期。

	双峰谱只有把两峰分开取峰，风浪峰才能不被更高的涌浪峰吞掉（argmax 只给一个）。

	split_period 给定（>0）时按该周期硬分带；为 None 时自动取两主峰间的最深谷底
	作为分带界，找不到两个峰则退化为单峰（两侧同值）。

	返回 dict：tp_swell / tp_wind / f_swell / f_wind / split_period / auto_split
	  / prom_swell / prom_wind（各子带内峰值 prominence）/ n_bins_swell / n_bins_wind
	"""
	if freqs is None or S is None:
		return None
	freqs = np.asarray(freqs, dtype=float)
	S = np.asarray(S, dtype=float)
	if freqs.size != S.size or freqs.size < 8:
		return None
	f_lo = 1.0 / max(float(max_period), 1e-6)
	f_hi = 1.0 / max(float(min_period), 1e-6)

	auto_split = False
	f_split = float("nan")
	if split_period is not None and float(split_period) > 0.0:
		f_split = 1.0 / float(split_period)
	else:
		auto_split = True
		two = spectral_peaks(freqs, S, min_period, max_period, n_peaks=2)
		if two is not None and two["n_peaks"] >= 2:
			a, b = two["peaks"][0], two["peaks"][-1]
			# 谷底频率作为分带界
			band = np.flatnonzero((freqs >= a["freq"]) & (freqs <= b["freq"]))
			if band.size >= 3:
				f_split = float(freqs[int(band[int(np.argmin(S[band]))])])

	def _best(f_lo_b, f_hi_b):
		sel = np.flatnonzero((freqs >= f_lo_b) & (freqs <= f_hi_b))
		if sel.size < 2:
			return None
		i = int(sel[int(np.argmax(S[sel]))])
		neigh = [float(S[j]) for j in range(max(0, i - 2), min(S.size, i + 3)) if j != i]
		base = float(np.mean(neigh)) if neigh else 0.0
		return {
			"idx": i,
			"freq": float(freqs[i]),
			"period": float(1.0 / freqs[i]) if freqs[i] > 0.0 else float("nan"),
			"power": float(S[i]),
			"prominence": float(max(0.0, float(S[i]) - base)),
			"n_bins": int(sel.size),
		}

	if not np.isfinite(f_split) or f_split <= f_lo or f_split >= f_hi:
		# 无有效分带界 → 单峰回退
		one = _best(f_lo, f_hi)
		if one is None:
			return None
		return {
			"tp_swell": one["period"], "tp_wind": one["period"],
			"f_swell": one["freq"], "f_wind": one["freq"],
			"split_period": float(1.0 / f_split) if np.isfinite(f_split) and f_split > 0 else float("nan"),
			"auto_split": auto_split,
			"prom_swell": one["prominence"], "prom_wind": one["prominence"],
			"n_bins_swell": one["n_bins"], "n_bins_wind": one["n_bins"],
		}

	sw = _best(f_lo, f_split)          # 低频 = 长周期 = 涌浪
	wd = _best(f_split, f_hi)          # 高频 = 短周期 = 风浪
	if sw is None and wd is None:
		return None
	if sw is None:
		sw = wd
	if wd is None:
		wd = sw
	return {
		"tp_swell": sw["period"], "tp_wind": wd["period"],
		"f_swell": sw["freq"], "f_wind": wd["freq"],
		"split_period": float(1.0 / f_split),
		"auto_split": auto_split,
		"prom_swell": sw["prominence"], "prom_wind": wd["prominence"],
		"n_bins_swell": sw["n_bins"], "n_bins_wind": wd["n_bins"],
	}


def mean_upcrossing_period(series_list, min_period: float = 1.0, max_period: float = 30.0) -> Optional[float]:
	"""全部探针零上跨平均周期：总上跨次数 / 总时长（跨探针汇总，等价按波数加权）。"""
	total_cross = 0
	total_time = 0.0
	for series in series_list:
		if series is None or len(series) < 64:
			continue
		t_arr = np.array([t for t, _ in series], dtype=float)
		z_arr = np.array([z for _, z in series], dtype=float)
		span = t_arr[-1] - t_arr[0]
		if span < 60.0:
			continue
		zg = z_arr - float(np.mean(z_arr))
		cross = np.where((zg[:-1] < 0.0) & (zg[1:] >= 0.0))[0]
		if cross.size < 1:
			continue
		total_cross += int(cross.size)
		total_time += span
	if total_cross < 2 or total_time <= 0.0:
		return None
	return float(total_time / float(total_cross))


def time_series_sigma(
	series_list,
	min_span_sec: float = 60.0,
	detrend_linear: bool = False,
) -> Optional[Tuple[float, float, int]]:
	"""探针波面**时间序列**的 σ 与 Hs = 4σ（逐探针 σ 取中值融合）。

	与"空间快照 σ"（对单帧内全部点的 z 求标准差）不同，这里对**每个探针**的
	η(t) 求时间标准差。物理上 σ² = m0 = 波面高程方差，与主波长是否超过视场
	尺度无关，故**无条件成立**；空间快照法在主波长 λ ≳ 视场 L 时会低估 σ。

	参数：
		series_list:    每探针 (t, z) 序列的列表（ZC 探针源，同一批数据）
		min_span_sec:   序列最短时间跨度（短于此则跳过该探针）
		detrend_linear: 是否先做线性去趋势（抑制窗口内水位漂移对 σ 的放大）

	返回 (Hs_4sigma, sigma, n_used)；无有效探针时返回 None。
	"""
	sigmas = []
	for series in series_list:
		if series is None or len(series) < 64:
			continue
		t_arr = np.array([t for t, _ in series], dtype=float)
		z_arr = np.array([z for _, z in series], dtype=float)
		if t_arr.size < 2 or (t_arr[-1] - t_arr[0]) < float(min_span_sec):
			continue
		ok = np.isfinite(t_arr) & np.isfinite(z_arr)
		if ok.sum() < 64:
			continue
		t_arr = t_arr[ok]
		z_arr = z_arr[ok]
		if detrend_linear:
			# 最小二乘线性去趋势：z - (a t + b)
			at = np.vstack([t_arr, np.ones_like(t_arr)]).T
			coef, *_ = np.linalg.lstsq(at, z_arr, rcond=None)
			z_arr = z_arr - at @ coef
		else:
			z_arr = z_arr - float(np.mean(z_arr))
		s = float(np.sqrt(np.mean(z_arr ** 2)))
		if np.isfinite(s) and s > 0.0:
			sigmas.append(s)
	if not sigmas:
		return None
	sigma = float(np.median(sigmas))
	return 4.0 * sigma, sigma, len(sigmas)


# 半正态分布 top-1/3 均值系数：E[top-1/3 of |N(0,σ²)|] = HALF_NORMAL_TOP13 · σ
# 解析值 1.4991（由 φ/Φ 闭式积分给出）。用于把"幅值上尾统计量"换算回 σ，
# 进而 Hs = 4σ。这是**解析常数**，不是从实验数据标定的经验系数。
HALF_NORMAL_TOP13 = 1.4991


def time_series_sig(
	series_list,
	min_span_sec: float = 60.0,
	top_frac: float = 1.0 / 3.0,
	detrend_linear: bool = False,
) -> Optional[Tuple[float, float, float, int, float, int]]:
	"""**时域 SIG**：汇总各探针 η(t) 的 |η| 样本取 top-frac 均值，再由半正态
	解析关系换算 Hs。

	与旧"空间快照 SIG"（对**单帧**点云取 |z−z̄| 后 2·A_sig）的本质差别：

	  空间版：统计量来自"域内一次空间快照"。长波（λ ≳ L）被空间平均抹平
	          ⇒ 几何性低估且**域依赖强**（第 2.6 轮 63 格 −3.6 % → −62 %），
	          只能靠 k_ap 反卷积补救。
	  时域版：统计量来自每个探针的**时间序列** ⇒ 时间维完整，无孔径抑制，
	          **与拟合域尺寸无关**。

	口径换算（解析，非经验）：
	    窄带高斯下  E[top-1/3 |N(0,σ²)|] = 1.4991 σ
	    ⇒ σ = A_sig / 1.4991 ⇒ Hs = 4σ = 4·A_sig / 1.4991 = 2.6682·A_sig
	  旧空间口径用 Hs = 2·A_sig（= 2.998σ = 0.7496·4σ）⇒ **定义性 −25 % 偏差**。

	样本**汇总**（跨探针 × 跨时间）而非逐探针算再取中值：尾部 1/3 分位需要足够
	样本量（300 s × 10 Hz × 探针数），逐探针样本不足会使尾均值不稳。

	返回 (Hs, A_sig, sigma, n_probes, span_sec, n_samples)；无有效探针返回 None。
	"""
	chunks = []
	spans = []
	for series in series_list:
		if series is None or len(series) < 64:
			continue
		t_arr = np.array([t for t, _ in series], dtype=float)
		z_arr = np.array([z for _, z in series], dtype=float)
		if t_arr.size < 2:
			continue
		span = float(t_arr[-1] - t_arr[0])
		if span < float(min_span_sec):
			continue
		ok = np.isfinite(t_arr) & np.isfinite(z_arr)
		if ok.sum() < 64:
			continue
		t_arr = t_arr[ok]
		z_arr = z_arr[ok]
		if detrend_linear:
			at = np.vstack([t_arr, np.ones_like(t_arr)]).T
			coef, *_ = np.linalg.lstsq(at, z_arr, rcond=None)
			z_arr = z_arr - at @ coef
		else:
			z_arr = z_arr - float(np.mean(z_arr))
		chunks.append(np.abs(z_arr))
		spans.append(span)
	if not chunks:
		return None
	pool = np.concatenate(chunks)
	pool = pool[np.isfinite(pool)]
	if pool.size < 64:
		return None
	sigma = float(np.sqrt(np.mean(pool ** 2)))
	if (not np.isfinite(sigma)) or sigma <= 0.0:
		return None
	frac = min(1.0, max(0.05, float(top_frac)))
	k = max(1, int(np.ceil(pool.size * frac)))
	a_sig = float(np.mean(np.sort(pool)[::-1][:k]))
	hs = 4.0 * a_sig / HALF_NORMAL_TOP13
	return (
		float(hs),
		float(a_sig),
		sigma,
		len(chunks),
		float(np.median(spans)) if spans else float("nan"),
		int(pool.size),
	)


def update_probe_grid(
	points: np.ndarray,
	stamp,
	state: dict,
	*,
	nx: int,
	ny: int,
	radius_m: float,
	partition: str = "kdtree",
	min_points: int,
	series_mode: str,
	window_sec: float,
	compute_period: float,
	min_period: float,
	max_period: float,
) -> Optional[Tuple[float, float, int, np.ndarray, np.ndarray]]:
	"""每帧聚合网格探针样本，节流计算集合谱。

	state 为 dict（调用方持有）：{"centers": (N,2), "series": [deque, ...], "last_compute": t}
	返回 None（未到计算周期/数据不足）或 (Hm0, Tp, n_used, freqs, S)。
	"""
	if points is None or points.size == 0 or points.shape[1] < 3:
		return None
	x = points[:, 0]
	y = points[:, 1]
	z = points[:, 2]
	mask = np.isfinite(z)
	if not mask.any():
		return None
	x = x[mask]; y = y[mask]; z = z[mask]
	t_now = float(stamp.to_sec()) if hasattr(stamp, "to_sec") else 0.0

	centers = state.get("centers")
	if centers is None or len(centers) == 0:
		if str(partition).lower() == "kdtree":
			centers, boxes = build_probe_partition(x, y, nx, ny)
			state["boxes"] = boxes
		else:
			centers = build_grid_centers(x, y, nx, ny)
		state["centers"] = centers
		state["series"] = [deque() for _ in range(centers.shape[0])]
		state["last_compute"] = 0.0
	series_list = state.get("series")
	if series_list is None or len(series_list) != centers.shape[0]:
		series_list = [deque() for _ in range(centers.shape[0])]
		state["series"] = series_list

	min_pts = max(1, int(min_points))
	use_mean = str(series_mode).lower() == "mean"
	boxes = state.get("boxes") if str(partition).lower() == "kdtree" else None
	assign = assign_probe_boxes(x, y, boxes) if boxes is not None else None
	for i in range(centers.shape[0]):
		if assign is not None:
			m = assign == i
		else:
			cx, cy = centers[i, 0], centers[i, 1]
			m = (np.abs(x - cx) <= r) & (np.abs(y - cy) <= r)
		if np.count_nonzero(m) < min_pts:
			continue
		z_probe = z[m]
		z_val = float(np.mean(z_probe)) if use_mean else float(np.median(z_probe))
		if np.isfinite(z_val):
			series_list[i].append((t_now, z_val))

	cut = t_now - max(30.0, float(window_sec))
	for series in series_list:
		while series and series[0][0] < cut:
			series.popleft()

	if t_now - float(state.get("last_compute", 0.0)) < max(1.0, float(compute_period)):
		return None
	state["last_compute"] = t_now
	return _probe_spectrum(series_list, min_period, max_period)
