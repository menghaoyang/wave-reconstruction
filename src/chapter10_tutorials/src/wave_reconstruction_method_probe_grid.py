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


def _window_tapers(n: int, window: str = "tukey", n_tapers: int = 1):
	"""返回一组窗/锥度（各长度 n），用于周期图平均。

	- n_tapers > 1：正弦锥度（Riedel-Sørensen，DPSS 的解析近似）。**关键优势**：
	  不缩短段长就能把谱估计的有效自由度提高约 n_tapers 倍。Hann 的等效观测长度
	  只有约 N/2（相对矩形窗，Hm0 标准差约为 2 倍），而 K 个正交锥度的平均可把
	  方差压到约 1/√K，且频率分辨率 df 不变。
	- window="hann" / "rect" / "tukey"（默认）：tukey(0.25) 旁瓣可控，而有效观测
	  长度只损失 12.5%，优于 Hann 的约 50%。
	"""
	k = max(1, int(n_tapers))
	if k > 1:
		t = np.arange(n, dtype=float)
		norm = math.sqrt(2.0 / (n + 1.0))
		return [norm * np.sin(math.pi * (j + 1) * (t + 1) / (n + 1.0)) for j in range(k)]
	name = str(window).lower()
	if name == "hann":
		return [np.hanning(n)]
	if name == "rect":
		return [np.ones(n)]
	r = max(1, int(round(0.125 * n)))
	w = np.ones(n)
	w[:r] = 0.5 * (1.0 - np.cos(np.pi * np.arange(r) / r))
	w[-r:] = w[:r][::-1]
	return [w]


def _probe_spectrum(
	series_list,
	min_period: float,
	max_period: float,
	seg_sec: float = 295.0,
	overlap: float = 0.5,
	window: str = "hann",
	n_tapers: int = 1,
	level_mode: str = "variance",
	diag: Optional[dict] = None,
) -> Optional[Tuple[float, float, int, np.ndarray, np.ndarray]]:
	"""多探针集合谱：固定段长窗/多锥度周期图在全部探针×全部段上平均 → (Hm0, Tp, n_used, freqs, S)。

	R5.0 能量口径改造（2026-11-01）。定量依据见 `tools/diag_collspec_rootcause2.py`
	与 `src/docs/report/20261101_five_estimators_paper/集合谱Hm0偏低本质分析与修复.md`：
	`level_mode="variance"`（默认）时 **Hm0 不再取自谱积分，而取自同一批探针序列的
	集合方差**（Parseval 恒等 m0 = var(η)），S 按 ∫S df ≡ m0 保形缩放。
	  理由：谱积分与序列方差是同一个量，但"单段周期图"对 m0 是极低自由度的估计量，
	  再经 Hm0=4√m̂0 的凹性读数与末端中位数，实测系统性偏低 −5%~−29%；120 种子仿真
	  显示该偏差随平均段数 K 单调消失（K=1 −2.6% / K=13 −0.0% / K=28 +0.3%），故属
	  统计自由度问题而非物理缺陷（理想固定点连续采样与随机撒点结果逐位相同，阵列
	  响应与点饥饿均已被排除）。方差估计不受 K 约束，偏差回落到 4σ 的 ±5%。
	  谱形状完整保留：Tp / Tm01 / 双峰均取自 S，且它们对标度不变。
	`level_mode="spectral"` 保留旧行为，供 A/B 对照。
	n_used 语义修正：返回**参与平均的周期图个数**（段数 × 锥度数）。此前该值被发布成
	"n_probes_used"，线上恒为 1 —— 即实际只有 1 个周期图、完全没有平均。

	窗/锥度默认 hann + 单锥度，是刻意选择：能量与形状已解耦，一律用方差定标时窗
	型对 Hm0 **完全无影响**（实测 spectral→variance 后 hann/K1 与 tukey/K4 的 Hm0
	逐位相同），而形状（Tp/峰位）需要**最低泄漏 + 最窄主瓣**，故保留生产上已验证的
	Hann 单锥度。多锥度（K>1）虽能压低谱方差，但主瓣变宽会把双峰之间的谷底填高，
	实测使 Tp 从 15.3 s 漂到 13.9 s，仅在 level_mode="spectral" 下才值得启用。

	R3.8 采纳：段长 120→300 s（df 1/120→1/300，与 lse_spectrum 同分辨率，双峰互泄
	减弱）+ 50% 重叠（段数增加，谱方差下降）。
	R3.11 修正：seg_sec 300→295。zc 滑窗恰为 300 s 截断，span∈(300-dt, 300] 严格
	小于 300（t0==cut 浮点不可能），seg_sec=300 时 `span < seg_sec` 永真 → 永远
	return None（r39 起 probe_grid 0 行回归根因，此前被 ZC 崩溃掩盖）。295 留出
	≥ 帧间隔余量，df=1/295 与 1/300 口径差 <2%。"""
	seg_list = []
	dt_ref = None
	# ── 能量口径（与谱完全解耦，放在最前）────────────────────────────
	# Hm0 = 4√m0 的 m0 就是方差。谱只是方差的一种低自由度实现，没有理由
	# 让"能不能算出谱"去决定"能不能报能量"。缓存短（CPU 抖动/帧率下降）
	# 时谱算不出，但方差仍然可估。阈值放到 8 个样本。
	probe_var = []
	for series in series_list:
		_ap = _as_tz_arrays(series)
		if _ap is None or _ap[0].size < 8:
			continue
		_z = _ap[1]
		_v = float(np.var(_z))
		if np.isfinite(_v) and _v > 0.0:
			probe_var.append(_v)
	probe_var_med = float(np.median(probe_var)) if probe_var else None
	hm0_var = 4.0 * float(np.sqrt(probe_var_med)) if probe_var_med else float("nan")
	n_probes_energy = len(probe_var)

	def _emit_energy_only(reason: str):
		"""谱成形不了时仍出能量口径（variance 模式下 Hm0 不依赖谱）。"""
		if str(level_mode).lower() != "variance" or not np.isfinite(hm0_var):
			return None
		if diag is not None:
			diag.update({
				"hm0_spec_raw": float("nan"),
				"hm0_var_raw": float(hm0_var),
				"capture_ratio": float("nan"),
				"n_periodograms": 0,
				"n_probes_spec": 0,
				"n_probes_energy": int(n_probes_energy),
				"seg_sec": float("nan"),
				"seg_sec_req": float(seg_sec),
				"level_mode": str(level_mode),
				"spec_skip": str(reason),
			})
		return hm0_var, float("nan"), int(n_probes_energy), np.array([]), np.array([])

	# ★ dt 探测不能带 span 门槛：否则 span<seg_sec 时 dt_ref 永远为 None，
	#   自适应段长逻辑（下方 seg_eff）根本到不了。这里只按"序列足够长"探测。
	for series in series_list:
		_ap = _as_tz_arrays(series)
		if _ap is None or _ap[0].size < 16:
			continue
		t_arr = _ap[0]
		if t_arr.size < 2:
			continue
		d_med = float(np.median(np.diff(t_arr)))
		if d_med > 0.0:
			dt_ref = min(0.5, max(0.05, d_med))
			break

	if dt_ref is None:
		return _emit_energy_only("too_few_samples")

	# ★ 自适应段长（R5.3 在线验证发现）：原实现要求 span ≥ seg_sec(=295) 才准入，
	#   而 ZC 缓冲按 t_now−300 s 截断、帧间隔 ~0.95 s，稳态 span 在 289–299 间抖动
	#   （探针偶发漏采）。一旦 span<295 就整条链返回 None —— 实测约 50% 帧丢谱，
	#   probe_grid 在 600 s 内只发布 5 次。现改为：可用 span 不足时把段长收缩到
	#   span−2·dt（保底 0.70×seg_sec），只留一个硬下限不留抖动阈值。
	span_avail = 0.0
	for series in series_list:
		_ap = _as_tz_arrays(series)
		if _ap is None or _ap[0].size < 64:
			continue
		_s = float(_ap[0][-1] - _ap[0][0])
		if _s > span_avail:
			span_avail = _s
	seg_min = 0.70 * float(seg_sec)
	if span_avail < seg_min:
		return _emit_energy_only("span_short")
	seg_eff = min(float(seg_sec), span_avail - 2.0 * float(dt_ref))
	seg_eff = max(seg_eff, seg_min)
	n_seg = max(64, int(round(seg_eff / dt_ref)))
	# 统一重采样到参考 dt（探针同帧率，通常一致；此处保证频率网格严格对齐）
	uniform = []
	for series in series_list:
		# 与上面的 dt 探测同一套准入条件：空/过短探针必须跳过，
		# 否则 t_arr[-1] 会 IndexError（原先无守卫，任一空探针即静默导致集合谱失效）
		_ap = _as_tz_arrays(series)
		if _ap is None or _ap[0].size < 64:
			continue
		t_arr, z_arr = _ap
		if t_arr.size < 2 or t_arr[-1] - t_arr[0] < seg_eff:
			continue
		tg = np.arange(t_arr[0], t_arr[-1], dt_ref)
		zg = np.interp(tg, t_arr, z_arr)
		uniform.append(zg - float(np.mean(zg)))


	fs = 1.0 / dt_ref
	taps = _window_tapers(n_seg, window, n_tapers)
	specs = []
	step = max(1, int(round(n_seg * (1.0 - float(overlap)))))  # R3.8：50% 重叠
	for zg in uniform:
		pos = 0
		while pos + n_seg <= zg.size:
			seg = zg[pos : pos + n_seg]
			seg = seg - float(np.mean(seg))
			for w in taps:
				zf = np.fft.rfft(seg * w)
				# 单边 PSD：S(f)=2|F|²/(fs·Σw²)，∫S df = 段内方差（Parseval 一致）
				specs.append(2.0 * np.abs(zf) ** 2 / (fs * float(np.sum(w ** 2))))
			pos += step
		if step >= n_seg:
			break  # 无重叠时每序列只取首段（与旧逻辑一致）
	if not specs:
		return _emit_energy_only("no_segment")
	S = np.mean(np.vstack(specs), axis=0)
	n_periodograms = len(specs)  # 参与平均的周期图个数（段数 × 锥度数）
	n_probes_spec = len(uniform)  # 真正参与谱平均的探针数
	freqs = np.fft.rfftfreq(n_seg, dt_ref)
	df = fs / float(n_seg)
	if df <= 0.0:
		return _emit_energy_only("bad_df")
	m0_spec = float(np.sum(S) * df)
	if m0_spec <= 0.0:
		return _emit_energy_only("zero_m0")
	# ── 能量口径 ────────────────────────────────────────────────────────────
	# spectral：m0 = 谱全带积分（1 段时即"单周期图"，自由度极低 ⇒ 系统性偏低）
	# variance：m0 = 同批探针序列的集合方差（Parseval 恒等，无自由度问题）
	if str(level_mode).lower() == "variance" and probe_var_med:
		m0 = float(probe_var_med)
		if m0 > 0.0:
			S = S * (m0 / m0_spec)  # 保形标定：∫S df ≡ m0（Tp/Tm01 对标度不变）
	else:
		m0 = m0_spec
	hm0 = 4.0 * float(np.sqrt(m0))
	if diag is not None:
		# 谱能量采集率：原始谱 Hm0 / 方差锚定 Hm0。≈1 表示谱自身无系统漏能；
		# 明显<1 说明谱链路丢能量（段数少/窗过强/缓存未收敛），可直接作健康指标
		diag.update(
			{
				"hm0_spec_raw": 4.0 * float(np.sqrt(m0_spec)),
				"hm0_var_raw": 4.0 * float(np.sqrt(probe_var_med)) if probe_var_med else float("nan"),
				"capture_ratio": float((4.0 * np.sqrt(m0_spec)) / hm0) if hm0 > 0 else float("nan"),
				"n_periodograms": int(n_periodograms),
				"n_probes_spec": int(n_probes_spec),
				"n_probes_energy": int(len(probe_var)),
				"seg_sec": float(seg_eff),
				"seg_sec_req": float(seg_sec),
				"level_mode": str(level_mode),
			}
		)
	f_lo = 1.0 / max(float(max_period), 1e-6)
	f_hi = 1.0 / max(float(min_period), 1e-6)
	band = np.where((freqs >= f_lo) & (freqs <= f_hi))[0]
	if band.size < 2:
		return hm0, float("nan"), n_probes_spec, freqs, S
	ipk = int(band[int(np.argmax(S[band]))])
	f_pk = float(freqs[ipk])
	# ── R6.29：抛物线峰位插值 ────────────────────────────────────────
	# 原先 `tp = 1/f[argmax]` 直接取网格点，Tp 只能落在离散值上。
	# 网格间隔 df = fs/n_seg ≈ 2/590 = 0.00339 Hz，在 Tp=16~20 s 处
	# 对应台阶 0.8~1.2 s（相对 5~6%）—— 这是 Tp 历史取值只有 ~1100 个
	# 不同值的**唯一**原因（不是卡死）。实测 19.667/18.438/17.353/15.526/
	# 14.750 s 全部精确落在 (f−fmin)/df 的整数倍上。
	#
	# 三点抛物线插值把台阶降到 ~0.1 s，零额外计算开销。判据与 LSE 的
	# `_parab_tp` 一致：只在峰位于**带内**（两侧都有邻点）时插值；贴边时
	# 保持网格值（集合谱无 tp_edge 门控，贴边值由下游波陡判据兜底）。
	_inside = (ipk > int(band[0]) and ipk < int(band[-1])
	           and 0 < ipk < S.size - 1)
	if _inside and float(S[ipk]) > 0.0:
		y0, y1, y2 = float(S[ipk - 1]), float(S[ipk]), float(S[ipk + 1])
		den = y0 - 2.0 * y1 + y2
		if abs(den) > 1e-30:
			dd = float(np.clip(0.5 * (y0 - y2) / den, -0.5, 0.5))
			f_pk = float(freqs[ipk] + dd * df)
	tp = 1.0 / max(f_pk, 1e-9)
	if diag is not None:
		diag.update({
			"tp_grid_s": float(1.0 / max(float(freqs[ipk]), 1e-9)),
			"tp_interp_s": float(tp),
			"tp_ipk": int(ipk),
			"tp_at_edge": bool(not _inside),
		})
	return hm0, float(tp), n_probes_spec, freqs, S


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
		# R6.14：支持调用方预转换的 (t_arr, z_arr)，避免重复解包。
		_ap = _as_tz_arrays(series)
		if _ap is None or _ap[0].size < 64:
			continue
		t_arr, z_arr = _ap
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


def _as_tz_arrays(item):
	"""把单个探针序列统一成 (t_arr, z_arr)。

	支持两种输入：
	  ① 元素为 (t, z) 元组的序列（历史格式，内部转换）；
	  ② (t_arr, z_arr) 两个 ndarray 的元组（调用方已预转换，直接复用）。
	R6.14：让同一批探针数据在多个口径之间只转换一次。
	"""
	if item is None:
		return None
	if (isinstance(item, tuple) and len(item) == 2
			and isinstance(item[0], np.ndarray) and isinstance(item[1], np.ndarray)):
		return item[0], item[1]
	try:
		t_arr = np.array([p[0] for p in item], dtype=float)
		z_arr = np.array([p[1] for p in item], dtype=float)
	except (TypeError, IndexError, ValueError):
		return None
	return t_arr, z_arr


def time_series_sigma_and_sig(
	series_list,
	min_span_sec: float = 60.0,
	top_frac: float = 1.0 / 3.0,
	detrend_linear: bool = False,
	whiten: bool = True,
):
	"""一次遍历同时给出「时域 4σ」与「时域 SIG」（R6.14 合并）。

	原先 `time_series_sigma` 与 `time_series_sig` 各自对同一批探针序列做
	「转换 → 剔除非有限 → 去趋势 → 求 σ」，前处理完全相同；本函数合并为
	一次遍历，数值口径与两者各自独立实现**完全一致**（`whiten=False` 时）：

	  · 4σ ：逐探针 σ_i = sqrt(mean(z_i²))，取**中位** ⇒ Hs = 4·median(σ_i)
	  · SIG：汇总跨探针跨时间的 |z| ⇒ σ_pool = sqrt(mean(z²))，
	          A_sig = top-frac 均值 ⇒ Hs = 4·A_sig / HALF_NORMAL_TOP13

	R6.15 SIG 静海偏高修复（``whiten=True``，默认）
	------------------------------------------------
	**缺陷**：旧 SIG 把各探针的 |z| **直接拼在一起**取 top-frac 均值，再用
	``1.4991·σ_pool`` 换算。半正态关系 ``E[top1/3|N(0,σ²)|] = 1.4991σ`` 只对
	**单一 σ 的高斯分布**成立。探针之间有增益差异时（σ_i 不一致），合并分布的
	上尾样本会**优先由高 σ 探针贡献** ⇒ top-frac 均值 > 1.4991·σ_pool。
	而 σ_pool = sqrt(mean(σ_i²)) 是 σ_i 的 **RMS**，恒 ≥ median(σ_i)。
	两个效应同向叠加，探针 σ 离散度越大偏得越多。

	实测（同一时刻比值 SIG/4σ）：Hs 0.45 m 时 +0.4%，0.19 m 时 +16%，0.135 m
	时 +20%；同期 ``σ_pool/median(σ_i)`` 由 1.09 升到 1.36 —— 静海时本底噪声/
	响应差异在总 σ 中占比变大，正是该偏差的驱动量。

	**修复**：先按各探针自身 σ_i 把序列**白化**（u = z/σ_i），再在白化空间里
	汇总取 top-frac 均值 A_frac，最后乘回 **median(σ_i)**：

	    Hs_SIG = 4 · A_frac / 1.4991 · median(σ_i)

	  · 各探针都高斯 ⇒ A_frac ≡ 1.4991 ⇒ Hs_SIG ≡ 4·median(σ_i) = 4σ（与 4σ 同
	    估计量、同融合口径，且保留跨探针汇总的样本量优势）；
	  · 波形非高斯（真实海浪有正偏度）⇒ A_frac > 1.4991，SIG 才高于 4σ ——
	    这才是该口径应有的、有物理含义的信息，而不是探针增益差异。

	返回 (hs_4sigma, sigma_med, hs_tdsig, a_sig, sigma_pool,
	      n_probes, span_med, n_samples)；无有效探针返回 None。
	``a_sig`` / ``sigma_pool`` 仍按**物理幅值**报告（已乘回 sigma_med），
	与旧口径同量纲可比。
	"""
	sigmas = []
	chunks = []
	spans = []
	for item in series_list:
		arrays = _as_tz_arrays(item)
		if arrays is None:
			continue
		t_arr, z_arr = arrays
		if t_arr.size < 64 or z_arr.size < 64:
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
		sig_local = float(np.sqrt(np.mean(z_arr ** 2)))
		if np.isfinite(sig_local) and sig_local > 0.0:
			sigmas.append(sig_local)
			if whiten:
				# 白化：先归一到各自 σ_i，消除探针间增益差异对合并上尾的污染
				chunks.append(np.abs(z_arr) / sig_local)
			else:
				chunks.append(np.abs(z_arr))
		elif not whiten:
			chunks.append(np.abs(z_arr))
		spans.append(span)

	if not sigmas or not chunks:
		return None
	sigma_med = float(np.median(sigmas))
	hs_4sigma = 4.0 * sigma_med

	pool = np.concatenate(chunks)
	pool = pool[np.isfinite(pool)]
	if pool.size < 64:
		return None
	sigma_pool = float(np.sqrt(np.mean(pool ** 2)))
	if (not np.isfinite(sigma_pool)) or sigma_pool <= 0.0:
		return None
	frac = min(1.0, max(0.05, float(top_frac)))
	k = max(1, int(np.ceil(pool.size * frac)))
	a_pool = float(np.mean(np.sort(pool)[::-1][:k]))
	if whiten:
		# a_pool 是白化空间的无量纲上尾均值；乘回 median(σ_i) 得到等效物理幅值。
		# 各探针高斯时 a_pool ≡ HALF_NORMAL_TOP13 ⇒ Hs_SIG ≡ 4·median(σ_i)。
		a_sig = float(a_pool * sigma_med)
		sigma_pool = float(sigma_pool * sigma_med)
	else:
		a_sig = a_pool
	hs_tdsig = 4.0 * a_sig / HALF_NORMAL_TOP13
	return (
		float(hs_4sigma),
		float(sigma_med),
		float(hs_tdsig),
		float(a_sig),
		float(sigma_pool),
		int(len(sigmas)),
		float(np.median(spans)) if spans else float("nan"),
		int(pool.size),
	)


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
	spec_window: str = "hann",
	spec_tapers: int = 1,
	spec_level_mode: str = "variance",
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
			r = float(radius_m)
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
	return _probe_spectrum(
		series_list,
		min_period,
		max_period,
		window=spec_window,
		n_tapers=spec_tapers,
		level_mode=spec_level_mode,
	)
