#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R3.6：LSE 一体化谱估计（方向 + Hm0 + Tp + Tm01）。

核心：把窗内全部观测 (t,x,y,z) 用**方向相干的谱模型**拟合：
    z ≈ Σ_j [a_j cos(ω_j t − k_j s) + b_j sin(ω_j t − k_j s)],  s = x cosθ + y sinθ
- 正交频率网格 df = 1/T（严格正交，避免 log 网格共线导致幅值爆炸）；
- Hann 加权（WLS）+ 窗功率增益 1/U 解析归一（无经验系数）；
- 分离式展开 + Gram 预计算：cos(ωt) 每窗一次，每 θ 只算 O(NJ)；
- 输出 θ、σ_θ、Hm0、Tp（含插值）、Tm01、rss_norm。

不依赖 ROS，可离线单测。
"""
import math

import numpy as np

G = 9.81

# 方向扫描的跨轮缓存：θ 是慢变量（波向在分钟量级内基本不变）。
# 上一轮 (t0, dir_deg) 用于下一轮把粗扫收窄到以缓存为中心的扇区，
# 并做环绕有效性检查（粗扫最低点与缓存方向差超过扇区半宽则退回全扫）。
_DIR_CACHE = {"t": -1e18, "dir_deg": None, "span": 0.0}
_DIR_CACHE_MAX_AGE_SEC = 120.0

# σ_θ 的跨轮缓存（R6.22 降频）。σ_θ 只是**不确定度诊断量**，不进任何业务
# 口径；而它的跨窗 bootstrap 成本占单次估计的 66%（实测 13.73 s 中 9.1 s：
# 5 个窗口 × 60 个角度 + 5 次黄金细化 ≈ 300 次 lstsq）。σ 在分钟量级上是
# 慢变量（与 θ 同阶），因此按 `sigma_min_interval_sec` 复用上轮结果。
_SIGMA_CACHE = {"t": -1e18, "sigma": None}

try:
    from concurrent.futures import ThreadPoolExecutor
    _POOL = None
    _POOL_LOCK = __import__("threading").Lock()

    def _get_pool(workers):
        global _POOL
        with _POOL_LOCK:
            if _POOL is None:
                _POOL = ThreadPoolExecutor(max_workers=max(1, int(workers)))
            return _POOL
except Exception:  # pragma: no cover
    _POOL = None

    def _get_pool(workers):  # noqa: F811
        return None


def _remove_static_surface(t, x, y, z, cell_m=2.0, min_per_cell=32,
                           min_time_frac=0.5):
    """按 (x,y) 分格去掉**逐格时间均值**（静态空间面），返回 (残差, m0, 诊断)。

    R6.15：LSE 静海 Hm0 崩溃的根因修复。

    为什么必须做这件事
    ------------------
    `estimate_lse_spectrum` 的 m0 口径是 ``m0 = Var[z]``，而 z 是把**同一帧内
    不同 (x,y) 的点**与**不同时刻的点**拼成的一个池。对平稳海浪场，池方差 =
    时间方差 = m0（遍历性成立）；但补偿后的点云上还叠着一个**静态空间面**
    （残余倾斜、安装角误差、量程偏置），它在时间上几乎不变，却贡献了巨大的
    **空间**方差，被原样算进了 m0。

    实测证据（2026-11-20 静海，Hs(4σ)≈0.21 m ⇒ σ≈0.052 m）：

      · 整帧补偿后点云 ``z_std = 0.236 m`` ⇒ 4×0.236 = 0.94 m，与 LSE Hm0
        实测 0.73~0.79 m 同量级 —— 波面只占其中约 1/4.5；
      · ``corr(LSE_Hm0, 4σ) = −0.434``（海况越大反而越小）⇒ 报的不是波信号；
      · ``lse_rss_norm ≈ 3e−5``，拟合残差几乎为 0 ⇒ 静态面被低频基函数完美
        吸收，多余自由度同时把谱形拉到短周期端（Tp 中位 2.3~3.1 s，紧贴
        fmax=0.5 Hz 对应的 2 s 边）。
      · 高海况时波方差（0.21²=0.044）压倒静态项，故只在静海暴露：同一套代码
        在 Hs 0.45/0.58/0.84 m 时比值仅 1.16~1.25，Hs 0.19/0.17 m 时升到
        3.4/4.9。

    为什么是「逐格时间均值」而不是「逐帧去平面」
    --------------------------------------------
    R5.16 已证伪过逐帧去平面 —— 那会把长涌（λ ≫ 视场，在视场内本身就是纯
    倾斜面）一起减掉。逐格**时间**均值只去掉**时间上平稳**的那一部分，不触碰
    任何瞬时倾斜/波面，与每个探针各自减掉自身时间均值（4σ 的做法）是同一件
    事。

    参数
    ----
    cell_m : 分格边长（m）。需明显小于最短关注波长：T=2.5 s ⇒ λ≈9.8 m，
             2 m 格留 5 倍余量。
    min_per_cell : 每格最少样本数（少于则该格退回全局均值，不参与 m0）。
    min_time_frac: 每格样本的时间跨度至少要覆盖总跨度的这一比例，否则该格的
             时间均值会误减真实波面（样本挤在短时间内），判为不可用。

    返回
    ----
    (z_resid, m0, info)
      z_resid : 去掉逐格时间均值后的波面残差（与输入同形）
      m0      : 各有效格**时间方差的中位数**（与 4σ 的 median 融合同口径）；
                无有效格时为 nan
      info    : 诊断字典（n_cells/n_valid_cells/static_var/var_after/ok/reason）
    """
    info = {"ok": False, "reason": "", "cell_m": float(cell_m),
            "n_cells": 0, "n_valid_cells": 0,
            "static_var": float("nan"), "var_in": float("nan"),
            "var_after": float("nan"), "m0": float("nan")}
    z = np.asarray(z, dtype=np.float64)
    x = np.asarray(x, dtype=np.float64)
    y = np.asarray(y, dtype=np.float64)
    t = np.asarray(t, dtype=np.float64)
    if z.size < 64 or x.size != z.size or y.size != z.size or t.size != z.size:
        info["reason"] = "too_few_or_shape"
        return z, float("nan"), info
    if not (float(cell_m) > 0.0):
        info["reason"] = "cell_le0"
        return z, float("nan"), info
    ok = np.isfinite(x) & np.isfinite(y) & np.isfinite(z) & np.isfinite(t)
    if ok.sum() < 64:
        info["reason"] = "nonfinite"
        return z, float("nan"), info
    info["var_in"] = float(np.var(z[ok]))

    ix = np.floor((x - float(np.nanmin(x))) / float(cell_m)).astype(np.int64)
    iy = np.floor((y - float(np.nanmin(y))) / float(cell_m)).astype(np.int64)
    span_x = int(ix.max()) + 1
    key = ix * np.int64(max(1, span_x)) + iy
    uniq, inv, cnt = np.unique(key, return_inverse=True, return_counts=True)
    ncell = int(uniq.size)
    info["n_cells"] = ncell

    sums = np.bincount(inv, weights=z, minlength=ncell)
    means = sums / np.maximum(cnt, 1).astype(np.float64)
    # 每格时间跨度（用于判"样本是否在时间上铺开"）
    t_lo = np.full(ncell, np.inf)
    t_hi = np.full(ncell, -np.inf)
    np.minimum.at(t_lo, inv, t)
    np.maximum.at(t_hi, inv, t)
    t_all = float(t[ok].max() - t[ok].min())
    # R6.17：`min_per_cell` 要随样本量自适应。方向层（dir_decim_hz ×
    # dir_window_sec）只有 ~2500 个点、分 1 m 格后每格约 20 个；若硬卡 32，
    # 所有格都被判不可用 ⇒ 去静态面静默失效（实测 LSE θ 完全没变化）。
    _n_ok = int(np.count_nonzero(ok))
    mpc = int(min(max(6, int(min_per_cell)), max(6, _n_ok // 150)))
    usable = (cnt >= mpc)
    if t_all > 0.0:
        usable &= ((t_hi - t_lo) >= float(min_time_frac) * t_all)
    if not np.any(usable):
        info["reason"] = "no_usable_cell"
        return z, float("nan"), info

    gmean = float(np.mean(z[ok]))
    cell_mean = np.where(usable[inv], means[inv], gmean)
    resid = z - cell_mean
    info["ok"] = True
    info["n_valid_cells"] = int(np.count_nonzero(usable))
    info["static_var"] = float(max(0.0, info["var_in"] - float(np.var(resid[ok]))))
    info["var_after"] = float(np.var(resid[ok]))

    sq = np.bincount(inv, weights=resid * resid, minlength=ncell)
    var_cell = (sq / np.maximum(cnt, 1).astype(np.float64))[usable]
    var_cell = var_cell[np.isfinite(var_cell)]
    if var_cell.size == 0:
        info["reason"] = "var_nan"
        return z, float("nan"), info
    m0 = float(np.median(var_cell))
    info["m0"] = m0

    # ── R6.18：自相关外推去掉**白噪声**方差 ─────────────────────────────
    # 为什么不能直接用“逐帧平面残差”扣：实测那里面除了单点测距噪声，还含**真实
    # 的亚平面尺度波面**（现场全扣会把 m0 扣到真值的 0.48 倍 ⇒ LSE Hm0 −31%）。
    #
    # 白噪声只污染**零延迟**：R(k) 对 k≥1 不含噪声（逐点独立）。所以对每格
    # 的时间序列算 R(1)、R(2)、R(3)，用二次外推到 k=0 得**无噪声方差**：
    #     V = 3R(1) − 3R(2) + R(3)
    # 平滑波面的 R(k) 随 k 平滑变化，三点二次外推精度足够；采样不等间隔，
    # 故按“排序后的相邻样本对”取 R(k)，并要求实际 Δt 在 k·dt_med 的 ±40% 内。
    m0_ac = float("nan")
    try:
        m0_ac = _m0_from_autocorr(t[ok], resid[ok], inv[ok], usable, cnt, ncell)
    except Exception:
        m0_ac = float("nan")
    info["m0_ac"] = m0_ac
    return resid, m0, info


def _m0_from_autocorr(t, z, inv, usable, cnt, ncell, max_lag=3):
    """用自相关外推求**不含白噪声**的方差（逐格算，再取中位）。"""
    order = np.argsort(t, kind="mergesort")
    t = t[order]
    z = z[order]
    g = inv[order]
    vals = []
    for k in range(int(ncell)):
        if not usable[k]:
            continue
        m = (g == k)
        n = int(m.sum())
        if n < 20:
            continue
        tk = t[m]
        zk = z[m]
        dt = np.diff(tk)
        dt_med = float(np.median(dt)) if dt.size else 0.0
        if not (dt_med > 0.0):
            continue
        zc = zk - float(np.mean(zk))
        R = [float(np.mean(zc * zc))]
        ok_all = True
        for kk in range(1, int(max_lag) + 1):
            if n - kk < 8:
                ok_all = False
                break
            span = tk[kk:] - tk[:-kk]
            good = np.abs(span - kk * dt_med) <= 0.4 * kk * dt_med
            if int(good.sum()) < 6:
                ok_all = False
                break
            R.append(float(np.mean(zc[:-kk][good] * zc[kk:][good])))
        if not ok_all:
            continue
        v = 3.0 * R[1] - 3.0 * R[2] + R[3]
        if np.isfinite(v) and v > 0.0:
            vals.append(float(v))
    if not vals:
        return float("nan")
    return float(np.median(vals))


def _estimate_point_noise(t, x, y, z, min_pts=6):
    """估计**单点**激光测距噪声方差（逐帧去平面残差）。

    R6.16：LSE Hm0 静海残余 +70% 的根因修复。

    为什么需要
    ----------
    分离实验（tools/exp_lse_hm0_tp.py，真值 Hs=0.130 / Tp=16 s）：

      | 场景                | Hm0   | Tp    | dir   |
      |---------------------|-------|-------|-------|
      | 理想（无倾斜无噪声）  | 0.127 | 15.76 |  45.0 |
      | 只倾斜 1.0°           | 0.128 |  2.72 | 137.3 |
      | **只噪声 0.044 m**   | **0.217** | 15.76 |  92.0 |

    即：静态面已被 `_remove_static_surface` 去净（只倾斜时 m0 比值 0.98），
    残余 +70% 全部来自**单点激光测距噪声**。原因是对称性差别：
      · 探针（4σ）先对每个格内**数十到数百个点做空间平均**，噪声降到 ~1/√N；
      · LSE 为了控制耗时只保留 **~14 个单点/帧**（`_lse_points_budget`），
        每个点都是**未平均的原始测距**，噪声方差原样进入 m0。

    方法
    ----
    每个时刻（帧）内，波面在 40 m×3 m 视场内近似一个平面（λ=156 m 时离平面
    偏差只有 ~0.33A），而测距噪声是逐点独立的。于是对每帧拟合平面
    ``z = a + b·x + c·y``，残差方差以 (n−3) 为自由度就是该帧的噪声方差估计；
    跨帧取**中位**得 σ_noise²。

    偏差量级：波面离平面偏离 0.33A 会被一并计入，实测会高估 ~10% 的方差
    —— 宁略过扣，不会把真波扣穿。

    返回 (sigma2_noise, n_frames_used)；样本不足时返回 (0.0, 0)。
    """
    t = np.asarray(t, dtype=np.float64)
    x = np.asarray(x, dtype=np.float64)
    y = np.asarray(y, dtype=np.float64)
    z = np.asarray(z, dtype=np.float64)
    if t.size < 32 or x.size != t.size or y.size != t.size or z.size != t.size:
        return 0.0, 0
    order = np.argsort(t, kind="mergesort")
    t, x, y, z = t[order], x[order], y[order], z[order]
    # 帧边界：同一帧的采样共享同一时间戳
    edges = np.flatnonzero(np.diff(t) > 1e-9) + 1
    starts = np.concatenate(([0], edges))
    ends = np.concatenate((edges, [t.size]))
    var_list = []
    n_min = max(4, int(min_pts))
    for a, b in zip(starts, ends):
        m = int(b - a)
        if m < n_min:
            continue
        xs = x[a:b]
        ys = y[a:b]
        zs = z[a:b]
        # 平面拟合 z = c0 + c1 x + c2 y
        A = np.column_stack((np.ones(m), xs, ys))
        try:
            coef, *_ = np.linalg.lstsq(A, zs, rcond=None)
        except Exception:
            continue
        resid = zs - A @ coef
        v = float(resid.dot(resid)) / float(m - 3)
        if np.isfinite(v) and v > 0.0:
            var_list.append(v)
    if not var_list:
        return 0.0, 0
    return float(np.median(var_list)), len(var_list)


def _estimate_point_noise_nn(t, x, y, z, max_pts_per_frame=400):
    """用**帧内最近邻差分**估单点测距噪声方差（R6.23，取代平面拟合残差）。

    为什么必须换掉平面拟合
    ----------------------
    `_estimate_point_noise` 用「逐帧平面拟合残差 / (n−3)」。但 40 m×3 m 视场里
    长波在空间上近似平面 ⇒ 平面拟合把**真实亚平面波面**一并当成残差 ⇒ σ_n²
    系统性高估。合成实测（真值 σ_n=0.042 m ⇒ 0.001764）：

      | Hs | 平面拟合法 | 倍数 | 最近邻差分 | 倍数 |
      |---|---|---|---|---|
      | 0.2 | 0.00339 | **1.92×** | 0.00157 | **0.89×** |
      | 0.5 | 0.01258 | **7.13×** | 0.00164 | **0.93×** |
      | 1.0 | 0.01352 | **7.66×** | 0.00163 | **0.93×** |

    高估导致**过扣**：k=1 时 Hm0 误差 −42.6%/−48.8%/−9.8%（对应 Hs=0.2/0.5/1.0）。
    换成最近邻差分后倍数回到 0.89~0.93×，k=1 即为正确扣除。

    原理
    ----
    同一帧内**紧邻**的两点 (i, j)，波面差可线性化：
        z_i − z_j = (∇η·Δ_ij) + (ε_i − ε_j)
    取每个点的最近邻（|Δ| 最小 ⇒ ∇η·Δ 最小），则
        Var(z_i − z_j)/2 ≈ σ_n² + ½Var(∇η·Δ)
    只受**局部梯度**影响，不受大尺度波面污染。用 MAD 抗离群，消除少数
    真实陡坡点的干扰。

    返回 (sigma2, n_frames_used)。
    """
    t = np.asarray(t, dtype=np.float64)
    x = np.asarray(x, dtype=np.float64)
    y = np.asarray(y, dtype=np.float64)
    z = np.asarray(z, dtype=np.float64)
    ok = np.isfinite(t) & np.isfinite(x) & np.isfinite(y) & np.isfinite(z)
    if not ok.any():
        return 0.0, 0
    t, x, y, z = t[ok], x[ok], y[ok], z[ok]
    order = np.argsort(t, kind="mergesort")
    t, x, y, z = t[order], x[order], y[order], z[order]
    edges = np.flatnonzero(np.diff(t) > 1e-9) + 1
    starts = np.concatenate(([0], edges))
    ends = np.concatenate((edges, [t.size]))
    diffs = []
    n_used = 0
    cap = max(8, int(max_pts_per_frame))
    for a, b in zip(starts, ends):
        m = int(b - a)
        if m < 4:
            continue
        xs, ys, zs = x[a:b], y[a:b], z[a:b]
        if m > cap:  # 点多时等间隔抽稀，控制 O(m²) 距离矩阵
            k = np.linspace(0, m - 1, cap).astype(np.int64)
            xs, ys, zs = xs[k], ys[k], zs[k]
            m = cap
        d2 = ((xs[:, None] - xs[None, :]) ** 2 +
              (ys[:, None] - ys[None, :]) ** 2)
        np.fill_diagonal(d2, np.inf)
        j = np.argmin(d2, axis=1)                     # 每点的最近邻
        d = zs - zs[j]
        med = float(np.median(d))
        mad = float(np.median(np.abs(d - med)))
        if mad > 0.0:
            diffs.append(1.4826 * mad)
            n_used += 1
    if not diffs:
        return 0.0, 0
    # 每帧的鲁棒尺度 → 方差；σ_n² = (差分尺度)²/2
    s = float(np.median(diffs))
    return 0.5 * s * s, n_used


def _blocks_mean(samples, decim_hz=1.0):
    """1 Hz 降采样。

    R3.6 关键修正：**必须按帧抽取，不能对 x/y/z 分别块平均**。
    真实几何是每帧 n_pts 个随机撒点，跨帧同索引的 (x,y) 不同；对 x/y/z 各自
    求 1 s 块均值会得到 (x̄≈0, ȳ≈0, z̄≈0) 的假样本，把空间相位信息抹平
    （实测 θ 完全失效，RSS 面极差仅 2%）。按帧抽取保留每个点的 (x,y,z) 配对，
    仅牺牲 10 Hz 时间过采样（对 Tp≥3 s 无信息损失）。
    """
    s = np.asarray(samples, dtype=np.float64)
    if s.ndim != 2 or s.shape[1] < 4 or s.shape[0] == 0:
        return None
    order = np.argsort(s[:, 0], kind="mergesort")
    s = s[order]
    ok = np.isfinite(s).all(axis=1)
    if not ok.any():
        return None
    s = s[ok]
    t = s[:, 0]
    t0 = float(t[0])
    # 帧选择：每 1/decim_hz 秒保留该时间段内的**第一帧**（同帧全部点，因同帧
    # 各点共享同一时间戳，必须按时间戳去重而不是按行去重，否则一帧只剩 1 点）
    slot = np.floor((t - t0) * float(decim_hz)).astype(np.int64)
    keep_slots = set()
    keep_stamps = set()
    for i in range(t.size):
        k = int(slot[i])
        if k in keep_slots:
            continue
        keep_slots.add(k)
        keep_stamps.add(float(t[i]))
    return s[np.isin(t, list(keep_stamps))]


def _build_basis(t, u, z, omegas, ks, weights, chunk_rows=40000):
    """构造加权相位基 Gram 量（对给定方向 u = x cosθ + y sinθ）。

    返回 (Gcc, Gss, Gcs, Ctz, Stz, n, sumw2)

    R6.20：当行数超过 ``chunk_rows`` 时分块累加。原实现一次性建 C/S/Cw/Sw
    四个 (N×J) 数组，N=14 万行、J=60 时峰值 ≈ 4×67 MB；把 rows_total 提到
    30 万后 N 可达 14 万行，节点 RSS 会从 123 MB 涨到 ~500 MB（本机 swap 已
    满）。分块后峰值降为 J² 级。行数 ≤ chunk_rows 时走原路径，结果**逐位相同**。
    """
    J = int(omegas.size)
    n = int(t.size)
    step = n if int(chunk_rows) <= 0 else int(chunk_rows)
    if n <= step:
        ph = t[:, None] * omegas[None, :] - u[:, None] * ks[None, :]
        C = np.cos(ph)
        S = np.sin(ph)
        w = weights[:, None]
        Cw = C * w
        Sw = S * w
        zw = z * weights
        Gcc = C.T.dot(Cw)
        Gss = S.T.dot(Sw)
        Gcs = C.T.dot(Sw)
        Ctz = C.T.dot(zw)
        Stz = S.T.dot(zw)
        return Gcc, Gss, Gcs, Ctz, Stz
    Gcc = np.zeros((J, J), dtype=np.float64)
    Gss = np.zeros((J, J), dtype=np.float64)
    Gcs = np.zeros((J, J), dtype=np.float64)
    Ctz = np.zeros(J, dtype=np.float64)
    Stz = np.zeros(J, dtype=np.float64)
    for i0 in range(0, n, step):
        i1 = min(n, i0 + step)
        ph = t[i0:i1, None] * omegas[None, :] - u[i0:i1, None] * ks[None, :]
        C = np.cos(ph)
        S = np.sin(ph)
        w = weights[i0:i1, None]
        Cw = C * w
        Sw = S * w
        zw = z[i0:i1] * weights[i0:i1]
        Gcc += C.T.dot(Cw)
        Gss += S.T.dot(Sw)
        Gcs += C.T.dot(Sw)
        Ctz += C.T.dot(zw)
        Stz += S.T.dot(zw)
    return Gcc, Gss, Gcs, Ctz, Stz


def _solve_rss(Gcc, Gss, Gcs, Ctz, Stz, ridge=1e-10):
    """正规方程（2J×2J 分块）求解 → (rss, a, b)。"""
    J = Gcc.shape[0]
    M = np.zeros((2 * J, 2 * J), dtype=np.float64)
    M[:J, :J] = Gcc
    M[J:, J:] = Gss
    M[:J, J:] = Gcs.T
    M[J:, :J] = Gcs
    rhs = np.concatenate([Ctz, Stz])
    tr = float(np.trace(M)) / max(1, 2 * J)
    M.flat[:: 2 * J + 1] += ridge * (tr if tr > 0 else 1.0)
    try:
        coef = np.linalg.solve(M, rhs)
    except np.linalg.LinAlgError:
        return float("inf"), None, None
    a, b = coef[:J], coef[J:]
    # RSS = z'z − coef'·rhs
    rss = 0.0  # 用调用方传入的 z'z 补：返回残差的"未扣减"部分由上层处理
    return rss, a, b


def _coef_and_rss(Gcc, Gss, Gcs, Ctz, Stz, zz, ridge=1e-10, resid_fn=None):
    """正规方程求解 → (rss, (a,b))。

    R3.6 修复：**不能用 max(0, zz − coef·rhs)**。参数接近观测数时 coef·rhs 会
    因数值误差略超 zz，clip 后 RSS 塌平为 0，θ 扫描退化为 argmin(常数)→落在
    网格首端（实测 θ 恒 34.5° 且不随真值变化）。改为用 resid_fn(coef) 直接算
    残差平方和（精确、恒非负）。
    """
    J = Gcc.shape[0]
    M = np.zeros((2 * J, 2 * J), dtype=np.float64)
    M[:J, :J] = Gcc
    M[J:, J:] = Gss
    M[:J, J:] = Gcs.T
    M[J:, :J] = Gcs
    rhs = np.concatenate([Ctz, Stz])
    tr = float(np.trace(M)) / max(1, 2 * J)
    M.flat[:: 2 * J + 1] += ridge * (tr if tr > 0 else 1.0)
    try:
        coef = np.linalg.solve(M, rhs)
    except np.linalg.LinAlgError:
        return float("inf"), None
    if resid_fn is not None:
        rss = float(resid_fn(coef))
    else:
        rss = float(max(0.0, zz - coef.dot(rhs)))
    a, b = coef[:J], coef[J:]
    return rss, (a, b)


def _gate_tp(tp, tp_i, ipk, nf, edge_bins=2, enable=True):
    """R6.19：谱峰贴带边时不发布 Tp。返回 `(tp, tp_i, tp_edge)`。

    谱峰落在第一个/最后一个频点上时，`1/f` 给出的只是**带边值**：
      高频边 → Tp = 1/fmax = 2.0 s（现场多次出现 2.20/2.22 s）
      低频边 → Tp = 1/fmin = 33.3 s（2026-11-21 会话实测中位就是 33.33 s）
    两种都是“没找到真峰”的无信息输出，比报 NaN 更误导。

    `edge_bins` 默认 2：`nf_max=60`、`fmin=0.03` 时低频边到 T≈26.5 s、
    高频边到 T≈2.07 s，不会误杀 20~25 s 的长涌。
    """
    if not bool(enable):
        return float(tp), float(tp_i), ""
    n = int(nf)
    eb = max(1, int(edge_bins))
    i = int(ipk)
    if n <= 0 or i < 0:
        return float(tp), float(tp_i), ""
    if i <= eb - 1:
        return float("nan"), float("nan"), "low"
    if i >= n - eb:
        return float("nan"), float("nan"), "high"
    return float(tp), float(tp_i), ""


def _parab_tp(f, e, mask, df, edge_bins=1):
    """R3.8：带内 argmax + 抛物线峰位插值（tp = 1/(f_ipk + δ·df)，δ clamp ±0.5）。

    R6.19：返回 `(tp, at_edge)`。`at_edge` 表示**谱峰落在带的边缘 bin 上**
    （`edge_bins>0` 时是首/尾 `edge_bins` 个 bin）——此时 1/f 给出的是**带边值**
    而不是真实峰位，不能当周期发布（见 `estimate_lse_spectrum` 里的注释）。
    """
    idx = np.where(mask)[0]
    if idx.size == 0:
        return float("nan"), True
    ipk = int(idx[int(np.argmax(e[idx]))])
    tp = 1.0 / f[ipk]
    _eb = max(1, int(edge_bins))
    at_edge = (ipk <= int(idx[0]) + _eb - 1) or (ipk >= int(idx[-1]) - _eb + 1)
    if idx[0] < ipk < idx[-1] and e[ipk] > 0:
        y0, y1, y2 = e[ipk - 1], e[ipk], e[ipk + 1]
        den = y0 - 2.0 * y1 + y2
        if abs(den) > 1e-30:
            dd = float(np.clip(0.5 * (y0 - y2) / den, -0.5, 0.5))
            tp = 1.0 / (f[ipk] + dd * df)
    return tp, bool(at_edge)


def predict_lse_surface(model_snapshot, samples_txy):
    """用 LSE Stage B 快照预测 ``[t_sec, x_m, y_m]`` 位置的波面高度。

    快照或输入无效时返回与输入行数相同的 NaN 数组，供调用方 fail-open 为 UNKNOWN。
    """
    try:
        samples = np.asarray(samples_txy, dtype=np.float64)
    except (TypeError, ValueError):
        return np.zeros((0,), dtype=np.float64)
    if samples.ndim != 2 or samples.shape[1] < 3:
        return np.full((0,), float("nan"), dtype=np.float64)
    n = samples.shape[0]
    invalid = np.full((n,), float("nan"), dtype=np.float64)
    if not isinstance(model_snapshot, dict) or n == 0:
        return invalid
    try:
        direction = float(model_snapshot["dir_deg"])
        time_origin = float(model_snapshot["time_origin_sec"])
        frequencies = np.asarray(model_snapshot["f_line"], dtype=np.float64).reshape(-1)
        a = np.asarray(model_snapshot["a_coef"], dtype=np.float64).reshape(-1)
        b = np.asarray(model_snapshot["b_coef"], dtype=np.float64).reshape(-1)
    except (KeyError, TypeError, ValueError):
        return invalid
    if (frequencies.size == 0 or a.size != frequencies.size or b.size != frequencies.size
            or not np.isfinite(samples[:, :3]).all()
            or not np.isfinite([direction, time_origin]).all()
            or not np.isfinite(frequencies).all() or np.any(frequencies <= 0.0)
            or not np.isfinite(a).all() or not np.isfinite(b).all()):
        return invalid
    theta = math.radians(direction)
    omega = 2.0 * math.pi * frequencies
    wave_numbers = omega * omega / G
    along = samples[:, 1] * math.cos(theta) + samples[:, 2] * math.sin(theta)
    phase = (samples[:, 0, None] - time_origin) * omega[None, :] \
        - along[:, None] * wave_numbers[None, :]
    return np.sum(a[None, :] * np.cos(phase) + b[None, :] * np.sin(phase), axis=1)


def _golden(f, lo, hi, tol):
    invphi = (math.sqrt(5.0) - 1.0) / 2.0
    a, b = lo, hi
    c = b - invphi * (b - a)
    d = a + invphi * (b - a)
    fc, fd = f(c), f(d)
    for _ in range(200):
        if abs(b - a) <= tol:
            break
        if fc < fd:
            b, d, fd = d, c, fc
            c = b - invphi * (b - a)
            fc = f(c)
        else:
            a, c, fc = c, d, fd
            d = a + invphi * (b - a)
            fd = f(d)
    return 0.5 * (a + b), min(fc, fd)


def _refine_angle(rss_fn, th0, coarse_step_deg, tol_deg,
                  halfwidth_deg=1.5, fine_step_deg=0.30, map_angles=None):
    """第二遍角度细化：**并行细网格 + 抛物线插值**（替代串行 `_golden`）。

    R6.22：原实现在**全量行**上串行跑黄金分割（~13 次 lstsq，实测 4.05 s
    总量中的 1.8 s），是方向层最后的串行段。改为在 ``th0 ± halfwidth_deg``
    内铺点并行求 RSS，再对最低点做抛物线插值。

    **实测（79 点/帧、628 帧、seg07 Hs=2.0/dir=45，粗扫 @6° 并行）：**

    | 方案 | 点数 | 耗时 | dir | Hm0 |
    |---|---|---|---|---|
    | golden（回退） | 13 次串行 | 4.05 s | 45.04 | 1.914 |
    | ±1.5° step 0.15° | 21 | 4.48 s ↓**更慢** | 45.03 | 1.914 |
    | **±1.5° step 0.30°** | **11** | **2.84 s（1.43×）** | 45.03 | 1.914 |
    | ±1.5° step 0.60° | 6 | 1.93 s（2.10×） | 45.03 | 1.914 |

    选 0.30° 而非 0.60°：11 点抛物线插值误差 ~step²/8≈0.011°，余量大；
    0.60° 虽快一倍但插值误差 ~0.045°，换海况后鲁棒性未知。
    点数太多（如 21 点）反而**比 golden 慢**——线程池提交/回收开销 > 串行省下的。

    ``map_angles`` 为 ``None``、细网格异常或最低点落到**端点**时，回退
    ``_golden``（端点意味着真极值可能在窗口外，需要更宽的范围）。
    """
    lo = float(th0) - float(halfwidth_deg)
    hi = float(th0) + float(halfwidth_deg)
    step = max(float(fine_step_deg), 1e-3)
    n = int(round((hi - lo) / step)) + 1
    if map_angles is not None and n >= 3:
        grid = lo + step * np.arange(n, dtype=float)
        try:
            curve = np.asarray(map_angles(rss_fn, grid), dtype=float)
        except Exception:                                    # pragma: no cover
            curve = None
        if curve is not None and curve.size == grid.size \
                and np.all(np.isfinite(curve)):
            i = int(np.argmin(curve))
            # 最低点必须落在网格**内部**；若落在端点说明真极值可能在窗口外
            # （粗扫插值偏差过大），此时回退到范围更宽的黄金分割更安全。
            if 0 < i < curve.size - 1:
                best_th = float(grid[i])
                best_rss = float(curve[i])
                y0, y1, y2 = curve[i - 1], curve[i], curve[i + 1]
                den = y0 - 2.0 * y1 + y2
                if abs(den) > 1e-30:
                    d = float(np.clip(0.5 * (y0 - y2) / den, -1.0, 1.0)) * step
                    rss_v = float(y1 - 0.25 * (y0 - y2) * d)
                    if rss_v <= best_rss:
                        best_th, best_rss = float(grid[i] + d), rss_v
                return best_th, best_rss
    # 回退：原黄金分割（全量行）
    return _golden(rss_fn, float(th0) - 1.5 * float(coarse_step_deg),
                   float(th0) + 1.5 * float(coarse_step_deg), float(tol_deg))


def estimate_lse_spectrum(samples, window_sec=120.0, decim_hz=1.0,
                          fmin=0.03, fmax=0.50, taper="hann",
                          scan_step_deg=6.0, golden_tol_deg=0.1,
                          rss_invalid=0.6, sigma_windows=5,
                          dir_decim_hz=5.0, dir_window_sec=90.0,
                          tp_ratio=2.0, band_halfwidth=1.35, band_adaptive=True,
                          scan_coarse_decim=3, sigma_enable=True,
                          scan_threads=4, dir_cache_enable=True,
                          single_tp=False, hm0_level_mode="variance",
                          static_remove_cell_m=1.0, static_remove_for_fit=True,
                          point_noise_remove=False, nf_max=60,
                          point_noise_scale=1.0,
                          noise_est_method="nn",
                          static_remove_for_dir=False,
                          tp_edge_gate=True, tp_edge_bins=2,
                          dir_max_rows=0, sigma_min_interval_sec=60.0,
                          fine_scan_halfwidth_deg=1.5, fine_scan_step_deg=0.30,
                          dir_full_circle=True):
    """LSE 一体化：方向 + Hm0 + Tp + Tm01。

    R3.7：自适应双带边界——生成器 tp_auto=True 使 Tp1=5.1√Hs 随 Hs 变，固定带
    （0.035–0.07/0.07–0.30 Hz）只在 Hs≥3 匹配。以第一遍全带 Hm0 估 Tp1_est
    （tp_auto 同式），带中心 fp1=1/Tp1、fp2=fp1/tp_ratio，半宽 band_halfwidth；
    两带重叠或 band_adaptive=False 时回退固定带（band_used 留痕）。

    性能（实测 cProfile，热点全在 Stage A 的 43 次 `_design` 调用，占 95%）：
      * scan_threads>1：粗扫按角度切片并行（ThreadPoolExecutor；`np.linalg.lstsq`
        底层 BLAS 在 LAPACK 调用内释放 GIL，线程可真正并行）。
      * dir_cache_enable：θ 是慢变量，缓存上轮方向，下一轮只扫以缓存为中心的
        扇区（±6×scan_step），粗扫最低点落在扇区边缘时自动退回全扫——不会把
        真实方向锁死。缓存超过 120 s 自动失效。
    不做 lstsq → 正规方程替换：实测设计矩阵秩亏（cond~8e15，rank 82/96），
    正规方程会破坏 RSS 与方向解，已证伪。

    R6.34：``dir_full_circle=True``（默认）把方向扫描/输出从 **0~180°** 放开到
    **0~360°**。原来的 ``% 180.0`` 是**代码限制，不是物理二义**：深水色散
    ``k = ω²/g`` 是非线性的，θ 与 θ+180° 不会在多个频率上同时匹配，所以 RSS
    面本身能区分 180°。实测（5 Hz / 90 s / ±7 m / 0.07~0.28 Hz 波浪）：

      · 真实传播方向 45° ⇒ RSS 最小在 45°，反向（225°）RSS 是最小值的 340 倍
      · 真实传播方向 200° ⇒ RSS 最小在 200°，反向（20°）RSS 是最小值的 252 倍

    放开后的语义与用户要求一致：**输出即为传播方向**，
    迎浪（波从船首 +X 来、往船尾走）= **180°**，随浪 = **0°**。
    代价：冷启动全扫从 30 点变 60 点（仅首帧/扇区命中边缘时发生），
    稳态仍走 ±36° 扇区（13 点），成本不变。
    """
    out = dict(dir_deg=float("nan"), sigma_deg=float("nan"), hm0_m=float("nan"),
               tp_s=float("nan"), tp_s_interp=float("nan"), tm01_s=float("nan"),
               tp_swell_s=float("nan"), tp_wind_s=float("nan"),
               tp_swell_a=float("nan"), tp_wind_a=float("nan"),
               tp_swell_fix=float("nan"), tp_wind_fix=float("nan"),
               band_used="none", tp1_est=float("nan"),
               rss_norm=float("nan"), n_samples=0, span_sec=0.0, valid=False,
               static={}, var_obs=float("nan"), m0_used=float("nan"),
               tp_raw_s=float("nan"), tp_edge="", n_freq=0,
               dir_rows_used=0, model_snapshot=None)
    if samples is None:
        return out
    s = np.asarray(samples, dtype=np.float64)
    if s.ndim != 2 or s.shape[1] < 4:
        return out
    t_end = float(np.nanmax(s[:, 0]))
    s = s[s[:, 0] >= (t_end - float(window_sec))]
    # ── 不做去平面（R5.16 决定）────────────────────────────────────────
    # 曾有"补偿后残余倾斜使 Hm0 偏高"的假设，并试过整窗拟合平均平面。
    # 但论文 §3.1 已记录：**逐帧/逐窗平面去趋势会削掉长波的倾斜分量**，
    # 而长涌（Tp=20 s ⇒ λ≈600 m）在十几米视场内本身就是一个纯倾斜面，
    # 去平面等于把它一起减掉 —— 那才是"波高被低估"的首要嫌疑。
    # 因此 LSE 保持**原样输入**，倾斜问题在姿态补偿链路解决，不在谱估计里做。
    blk = _blocks_mean(s, decim_hz)
    if blk is None or blk.shape[0] < 32:
        out["fail"] = "blocks_mean_too_few"
        return out
    t_raw = blk[:, 0]
    x, y, z = blk[:, 1], blk[:, 2], blk[:, 3]
    # ── R6.15：静态空间面诊断（**只用于能量口径 m0**）──────────────────
    # 只用 m0 = 各格**时间**方差的中位数（已扣掉静态面），不再用全局池方差；
    # Stage-B 系数求解与方向层保持原样 —— 实测改动它们会改变 Tp/θ，而 Stage-B
    # 本身是病态的（cond~8e15），改了反而引入回归。
    _static_info = {"ok": False, "reason": "disabled"}
    _m0_cell = float("nan")
    _noise2 = 0.0
    # R6.16/R6.18：单点噪声必须用**原始** z 估计（帧内逐点噪声与分格无关；若先去
    # 静态面再估，结果会随 cell_m 漂移，实测 cell=1.0 时把噪声高估一倍）。
    # R6.18：**无论是否扣除都估**——它是判断“LSE Hm0 是否可信”的关键诊断量
    # （noise_ratio = σ_noise²/m0，接近或超过 1 说明静海下波信号已被单点噪声淹没）。
    # R6.23：改估法。原「逐帧平面拟合残差」在 40 m×3 m 视场里把**真实亚平面波面**
    # 一并当残差 ⇒ σ_n² 高估 1.9~7.7 倍 ⇒ 扣除时**过扣**（现场 LSE/4σ = 0.847，
    # −15.3%）。改用「帧内最近邻差分」后倍数回到 0.89~0.93×。
    # 旧值仍作为诊断保留（noise_sigma_plane_m），便于现场对比。
    _noise2_plane, _ = _estimate_point_noise(t_raw, x, y, z)
    if str(noise_est_method) == "plane":
        _noise2, _n_noise = _noise2_plane, int(_[1]) if False else 0
        _noise2, _n_noise = _estimate_point_noise(t_raw, x, y, z)
    else:
        _noise2, _n_noise = _estimate_point_noise_nn(t_raw, x, y, z)
    _static_info["noise_sigma_m"] = float(math.sqrt(max(_noise2, 0.0)))
    _static_info["noise_frames"] = int(_n_noise)
    _static_info["noise_sigma_plane_m"] = float(
        math.sqrt(max(_noise2_plane, 0.0)))
    if float(static_remove_cell_m) > 0.0:
        _z_nostatic, _m0_cell, _static_info2 = _remove_static_surface(
            t_raw, x, y, z, cell_m=float(static_remove_cell_m))
        _static_info2["noise_sigma_m"] = _static_info.get("noise_sigma_m", float("nan"))
        _static_info2["noise_frames"] = _static_info.get("noise_frames", 0)
        # R6.26：旧平面法估计值也要带出去，否则被 _static_info2 覆盖后丢失，
        # 无法在现场对照两种估法的偏差（这是「过扣」的直接证据来源）。
        _static_info2["noise_sigma_plane_m"] = _static_info.get(
            "noise_sigma_plane_m", float("nan"))
        _static_info2["noise_ratio"] = (
            float(_noise2) / float(_m0_cell)
            if np.isfinite(_m0_cell) and _m0_cell > 0.0 else float("nan"))
        _static_info = _static_info2
        if bool(static_remove_for_fit):
            # R6.16：静态面也必须从**拟合输入**中除去。
            # 分离实验证明：只倾斜 1° 时 Tp 从 16 s 掉到 2.72 s、θ 从 45° 漂到
            # 137°，而 m0 比值仍 0.98 —— 即 Tp/θ 的崩溃是"静态面进了拟合"，
            # 不是能量口径的问题。
            z = _z_nostatic
        del _z_nostatic
    n = int(t_raw.size)
    span = float(t_raw[-1] - t_raw[0])
    out["n_samples"] = n
    out["span_sec"] = span
    if n < 32 or span < 20.0:
        out["fail"] = "n_or_span_short"
        return out
    t = t_raw - t_raw[0]
    zz = float(z.dot(z))
    if zz <= 1e-18:
        out["fail"] = "zero_energy"
        return out

    # 正交频率网格 df = 1/T（T 用实际跨度）
    # R6.16：**必须封顶**。LSE 靠空间相位（k=ω²/g）分辨频率，视场 s 跨度约 42 m
    # 时 dk/df = 4πf/g ≈ 0.128 rad/m/Hz ⇒ 相位变 1 rad 需 Δf ≈ 0.185 Hz；
    # 而 df=1/300=0.0033 ⇒ 相邻频点空间相位只差 0.0025 rad，设计矩阵列近共线
    # （代码早先实测 cond~8e15、rank 82/96）。未封顶时 m0_spec 可达真值的 400 倍、
    # 谱被摊平成噪声、argmax 落到带边（实测 Tp 2.2~2.9 s）。
    df = 1.0 / max(span, 1e-6)
    nf = int(math.floor((fmax - fmin) / df)) + 1
    nf = max(8, min(nf, 512))
    if int(nf_max) > 0:
        nf = max(8, min(nf, int(nf_max)))
    # 封顶后频点不再等间隔 1/T，按 fmin..fmax 均匀重铺（保持正交性尽量好）
    f = fmin + (float(fmax) - float(fmin)) * np.arange(nf) / float(max(nf - 1, 1))
    # 抛物线插值用的实际频点间隔（封顶后与 1/T 不同，必须重算）
    df = float(f[1] - f[0]) if nf > 1 else float(df)
    omegas = 2.0 * math.pi * f
    ks = omegas * omegas / G

    # Hann 权（WLS）+ 窗功率增益
    if taper == "hann" and n > 4:
        w = 0.5 * (1.0 - np.cos(2.0 * math.pi * (t - t[0]) / max(span, 1e-6)))
    else:
        w = np.ones(n)
    U = float(np.mean(w * w))
    if U <= 1e-12:
        U = 1.0
    # 归一化权（避免数值尺度问题）
    w = w / math.sqrt(U)

    # ── Stage A：θ 用 log 网格 + 纯 lstsq（直接复用 R3.5 dir_lse 已验证路径）──
    # 教训：自建 Gram/ridge 正规方程在本参数比下会出现 RSS clip/求解退化；
    # dir_lse 的 _design + np.linalg.lstsq 已实测 0.005–0.83°，直接复用最稳。
    # R3.6 附录 A（用户指定）：θ 与 σ_θ 用 **5 Hz × 90 s**（450 样本），
    # 与谱的 1 Hz × 120 s 解耦——θ 对时间过采样不敏感但需要更多点做空间约束。
    from wave_reconstruction_method_dir_lse import _design
    _blk_a = _blocks_mean(np.asarray(samples, dtype=np.float64), dir_decim_hz)
    if _blk_a is None or _blk_a.shape[0] < 64:
        out["fail"] = "dir_block_too_few"
        return out
    _t_a = _blk_a[:, 0]
    _sel_a = _t_a >= (float(np.nanmax(_t_a)) - float(dir_window_sec))
    _blk_a = _blk_a[_sel_a]
    if _blk_a.shape[0] < 64:
        out["fail"] = "dir_window_too_few"
        return out
    # R6.20：方向层限行（dir_max_rows，<=0 关闭，**默认关闭**）。方向层的未知量
    # 只有 2×48=96 个，而 `_design` 的 lstsq 是 O(N·p²)；`_blocks_mean` 保留整帧
    # （同帧各点共享时间戳、不跨帧平均），所以 dir 层行数 = 帧数 × 每帧点数，会
    # 随 `lse_max_rows_total` 线性膨胀。实测 474 点/帧时方向层占单次 LSE 的 99.4%
    # （123.49 s vs 限行后 4.92 s）。
    # ❗但**默认必须关**：实测在静态面主导的场景（现场 x 向残余斜率 3.77°，静海
    # Hs≈0.2），θ 的 RSS 面近乎平坦，任何子采样都会让 θ 乱跳：
    #   不限行 47.8° / 限 2000 行 175.5° / 限 1000 行 33.9°，帧内均匀抽点也不救。
    # 真实 Hs≥1.0 的 5 个方向 bag 上则完全无害（175.1/4.8/45.0/90.2/134.8 全对）。
    # 因此仅作为 A/B 开关保留，勿在静海部署。
    if int(dir_max_rows) > 0 and _blk_a.shape[0] > int(dir_max_rows):
        _keep = np.linspace(0.0, float(_blk_a.shape[0] - 1),
                            int(dir_max_rows)).astype(np.int64)
        _blk_a = _blk_a[np.unique(_keep)]
    out["dir_rows_used"] = int(_blk_a.shape[0])
    tA = _blk_a[:, 0] - _blk_a[:, 0][0]
    xA, yA, zA = _blk_a[:, 1], _blk_a[:, 2], _blk_a[:, 3]
    if bool(static_remove_for_dir) and float(static_remove_cell_m) > 0.0:
        # R6.17：方向层去静态面，**默认关闭**——实测反而变差：
        #   θ_true=20/55/110/150 时，关 → 48.7/51.1/130.2/133.6，
        #   开 → 69.5/75.1/111.3/155.0（低角误差从 +29° 变成 +50°）。
        # 原因同梯度法：40 m×3 m 细长视场下静态 x 倾斜与波面 x 梯度不可分，
        # 而 θ 扫描只用到 log 网格 48 个频点，去掉静态面同时改变了有效的
        # 空间相位差结构。真正该修的是**残余倾斜本身**（安装角标定）。
        zA, _m0_a, _ = _remove_static_surface(
            _blk_a[:, 0], xA, yA, zA, cell_m=float(static_remove_cell_m))
    zzA = float(zA.dot(zA))
    if zzA <= 1e-18:
        return out
    # R6.20 试验结论（保留 geomspace，**不改默认**）：
    # geomspace(0.03,0.50,48) 最低段 Δf = 0.00188 Hz，而方向层时窗只有 90 s
    # ⇒ 瑞利分辨率 1/90 = 0.0111 Hz，Δf 仅为它的 0.17 倍，所以 cond ≈ 2.25e14、
    # 有效秩 84/96。换成 linspace（Δf = 0.01 Hz ≈ 0.9 个瑞利单元）后 cond = 4.36、
    # 满秩 96/96，在 5 个真实方向 bag（175/5/45/90/135°）上方向、Hm0、Tp 完全不变。
    # 但实测发现**不能改默认**：线性网格把拟合变“诚实”后，rss_norm 从 ~0 抬到
    # 0.34~0.41（静海合成），逼近 rss_invalid=0.6 门限；而现场实测云台沿 x 的
    # 残余斜率有 3.77°（远大于波面），静态面主导时 rss_norm 会直接超限 ⇒ 整路
    # LSE 返回 NaN。真正的病根是方向层缺一层不可建模的静态斜面，不是网格。
    om_log = 2.0 * math.pi * np.geomspace(fmin, fmax, 48)
    ks_log = om_log * om_log / G
    z_energy = zz

    def rss_log(th_deg):
        return _design(tA, xA, yA, zA, math.radians(th_deg), om_log, ks_log)[0]

    # R3.8：两段式扫描——粗扫在半降采样块上定位（成本减半），黄金细化回全块保精度
    _cd = max(1, int(scan_coarse_decim))
    if _cd > 1 and tA.size > 96:
        tC, xC, yC, zC = tA[::_cd], xA[::_cd], yA[::_cd], zA[::_cd]
        zzC = float(zC.dot(zC))

        def rss_coarse(th_deg):
            return _design(tC, xC, yC, zC, math.radians(th_deg), om_log, ks_log)[0] / max(zzC, 1e-18)
    else:
        def rss_coarse(th_deg):
            return rss_log(th_deg)

    # ── 角度网格：默认全 0..180°；有有效缓存时收窄到扇区 ──
    step = float(scan_step_deg)
    # R6.34：0~360（默认）或 0~180（回归对照）。_span 是角度量的周期。
    _span = 360.0 if bool(dir_full_circle) else 180.0
    full_grid = np.arange(0.0, _span, step)
    thetas = full_grid
    _cache_dir = _DIR_CACHE.get("dir_deg")
    _cache_age = float(t_raw[-1]) - float(_DIR_CACHE.get("t", -1e18))
    _cache_ok = (dir_cache_enable and _cache_dir is not None
                 and 0.0 <= _cache_age <= _DIR_CACHE_MAX_AGE_SEC)
    if _cache_ok:
        # 缓存方向两侧各 6 个步长（±36°@6°步长）：覆盖分钟量级的波向漂移
        lo = float(_cache_dir) - 6.0 * step
        hi = float(_cache_dir) + 6.0 * step
        # ★ 扇区**不取模**（R6.34）：`_design` 里的 cos/sin 本身以 360° 为周期，
        #   保留未折叠坐标才能让最低点索引在跨 0°/360° 时仍然**单调相邻**。
        #   旧代码写 `% 180.0`，扇区一旦跨过 0° 就会被拆成两段（如 cache=5° 时
        #   得到 [149,...,179, 1, 7, ..., 41]），于是 (a) 抛物线插值跨断点、
        #   (b) 「最低点落在扇区边缘」的判定失效。只在**最后**折叠一次。
        thetas = np.arange(lo, hi + 0.5 * step, step)

    def _eval_grid(grid):
        """并行求粗扫 RSS（lstsq 内部 BLAS 释放 GIL，线程可并行）。"""
        pool = _get_pool(scan_threads) if scan_threads and scan_threads > 1 else None
        if pool is None or grid.size < 4:
            return np.array([rss_coarse(th) for th in grid], dtype=float)
        chunks = np.array_split(grid, min(int(scan_threads), int(grid.size)))
        futs = [pool.submit(lambda g=c: [rss_coarse(th) for th in g]) for c in chunks]
        return np.concatenate([np.asarray(f.result(), dtype=float) for f in futs])

    def _map_angles(fn, grid):
        """并行 map 一个逐角度函数（复用同一线程池）。

        R6.21：σ_θ 自举原本是 ``[rss_k(thh) for thh in thetas]`` 的纯串行推导，
        占 79 点/帧档单次估计的 **66%**（实测 13.73 s 中 9.1 s），把整体并行加速
        比从 1.55×（关 sigma）拖到 1.16×。这里改为池化后，各角度完全独立，
        结果与串行逐位一致（仅累加顺序无关——每个元素单独求值）。
        """
        grid = np.asarray(grid, dtype=float)
        pool = _get_pool(scan_threads) if scan_threads and scan_threads > 1 else None
        if pool is None or grid.size < 4:
            return np.array([fn(th) for th in grid], dtype=float)
        chunks = np.array_split(grid, min(int(scan_threads), int(grid.size)))
        futs = [pool.submit(lambda g=c: [fn(th) for th in g]) for c in chunks]
        return np.concatenate([np.asarray(f.result(), dtype=float) for f in futs])

    curve = _eval_grid(thetas)
    if not np.all(np.isfinite(curve)):
        return out
    i0 = int(np.argmin(curve))
    d = 0.0
    if 0 < i0 < thetas.size - 1:
        y0, y1, y2 = curve[i0 - 1], curve[i0], curve[i0 + 1]
        den = y0 - 2 * y1 + y2
        if abs(den) > 1e-30:
            d = float(np.clip(0.5 * (y0 - y2) / den, -1, 1)) * float(step)
    th0 = float(thetas[i0] + d) % _span

    # 缓存扇区安全性检查：最低点落在扇区边缘 ⇒ 真方向可能在扇区外，退回全扫
    if _cache_ok and thetas.size > 3 and (i0 <= 1 or i0 >= thetas.size - 2):
        thetas = full_grid
        curve = _eval_grid(thetas)
        if not np.all(np.isfinite(curve)):
            return out
        i0 = int(np.argmin(curve))
        d = 0.0
        if 0 < i0 < thetas.size - 1:
            y0, y1, y2 = curve[i0 - 1], curve[i0], curve[i0 + 1]
            den = y0 - 2 * y1 + y2
            if abs(den) > 1e-30:
                d = float(np.clip(0.5 * (y0 - y2) / den, -1, 1)) * float(step)
        th0 = float(thetas[i0] + d) % _span

    th_hat, rss_min = _refine_angle(rss_log, th0, float(scan_step_deg),
                                    float(golden_tol_deg),
                                    float(fine_scan_halfwidth_deg),
                                    float(fine_scan_step_deg), _map_angles)
    th_hat %= _span
    if dir_cache_enable:
        _DIR_CACHE["t"] = float(t_raw[-1])
        _DIR_CACHE["dir_deg"] = float(th_hat)
        _DIR_CACHE["span"] = float(span)
    rss_norm = float(rss_min / zzA)
    if rss_norm > rss_invalid:
        out["fail"] = "rss_invalid"
        out["rss_norm"] = rss_norm
        return out

    # ── Stage B：在 th_hat 处用 df=1/T 正交网格 + Hann WLS 求谱矩（Hm0/Tp/Tm01）──
    th = math.radians(th_hat)
    u = x * math.cos(th) + y * math.sin(th)
    Gcc, Gss, Gcs, Ctz, Stz = _build_basis(t, u, z, omegas, ks, w)
    rss_b, ab = _coef_and_rss(Gcc, Gss, Gcs, Ctz, Stz, zz)
    if ab is None:
        return out
    a, b = ab
    e = 0.5 * (a * a + b * b)          # 已含 1/U 归一（w 已除 sqrt(U)）
    m0_spec = float(e.sum())
    # ── Hm0 能量口径（R5.14 关键修正）────────────────────────────────
    # 旧实现 Hm0 = 4√(Σ(a²+b²)/2)，在频率网格接近病态时**严重虚高**：
    # 相邻频点之间互相抵消，各自系幅值很大但总拟合很好 ⇒ Σ(a²+b²) 爆炸。
    # 实测合成正弦（幅 0.3 m ⇒ 真值 Hm0=0.849）：旧口径给 13.99 / 6.07 / 2.96
    # （随块数变化，永远偏大 2~16 倍），而观测方差给出 0.853 / 0.853 / 0.855。
    # 现场同样症状：Hm0 在 10→354 m 之间跳、rss 却只有 0.10~0.15。
    #
    # 这与集合谱的 `level_mode=variance` 是同一个教训（论文 §5.3）：
    #   m0 = Var[η] 是恒等式，谱积分只是它的一种低自由度实现。
    # 这里取 m0 = var(z) − rss/n（扣除未解释的噪声方差），
    # 再把谱形 S 按 m0_ratio 缩放以保持 ∫S df ≡ m0 ⇒ Tp / Tm01 不变。
    n_b = int(t.size)
    var_obs = float(np.var(z))
    # R5.15 修正：`_coef_and_rss` 在 resid_fn=None 时返回 max(0, zz − coef·rhs)，
    # 其中 zz 是**未加权**的 z'z，而 coef·rhs 是 **Hann 加权空间**的投影能量——
    # 两个度量不可相减，rss 会虚高（实测 rss/n=0.183 > var(z)=0.139）。
    # 于是 m0_var = var(z) − rss/n 变成负数，旧代码在此退回 m0_spec，
    # 而 m0_spec 正是会爆炸的那个口径（实测 Hm0 139~972 m）。
    # 因此：variance 模式下**只用 var(z)**，不做 rss 扣减（扣减项本身不可信）；
    # 且无论 m0_var 是否为正都不再退回 spec（spec 只由显式参数开启）。
    # R6.15：z 保持**原样参与拟合**；能量口径改用 _m0_cell（各格时间方差的中位数，
    #   已扣掉静态空间面），与 4σ 的 median(σ_i) 同口径；不可用时退回 var(z)。
    if hm0_level_mode == "variance" and var_obs > 0.0 and m0_spec > 0.0:
        _m0_use = float(_m0_cell) if np.isfinite(_m0_cell) and _m0_cell > 0.0 else var_obs
        # R6.18：单点测距噪声默认**不扣**。
        # 现场实测：扣则 m0 只剩真值的 0.475 倍（LSE Hm0 −31%），不扣则 2.93 倍
        # （+71%）。差异说明逐帧平面残差里除了单点噪声，还含**真实的亚平面尺度
        # 波面**，两者用 14 点/帧区分不开（自相关外推也不行：每格相邻样本间隔
        # ≈4.3 s ≈ T/4，R(1..3) 已在振荡区，外推无意义）。
        # ⇒ 静海下 LSE Hm0 是**采样受限**问题，只能靠提高 lse_max_rows_total
        #  （每帧点数）解决，不是估算方法问题。噪声水平已作为诊断输出。
        if bool(point_noise_remove) and float(_noise2) > 0.0:
            # R6.23：扣除系数 point_noise_scale（默认 1.0 = 原行为）。
            # 现场实测证明全额扣除会**过扣 1.48×**：LSE/4σ 中位 0.847（−15.3%），
            # 反推实际扣掉的方差是噪声方差的 1.48 倍。机理：
            # `_estimate_point_noise` 用「逐帧平面拟合残差/(n−3)」，而 40 m×3 m
            # 视场里长波近似平面 ⇒ 残差里除真噪声还含**真实亚平面波面**
            # ⇒ σ_n² 系统性偏高 ⇒ 过扣。
            # 合成定标（已知真值 + 已知 σ_n，见 tools/exp_lse_noise_k_calib.py）
            # 给出使 Hm0 误差最小的 k，见该脚本输出。
            _k = float(point_noise_scale)
            _m0_use = max(_m0_use - _k * float(_noise2), 0.05 * _m0_use)
        e = e * (_m0_use / m0_spec)   # 保形缩放：∫S df ≡ m0 ⇒ Tp/Tm01 不变
        m0 = float(_m0_use)
    else:
        m0 = m0_spec
    m1 = float((f * e).sum())
    hm0 = 4.0 * math.sqrt(max(m0, 0.0))
    tm01 = (m0 / m1) if m1 > 1e-30 else float("nan")
    ipk = int(np.argmax(e))
    tp = 1.0 / f[ipk]
    # 抛物线插值峰位
    tp_i = tp
    if 0 < ipk < nf - 1 and e[ipk] > 0:
        y0, y1, y2 = e[ipk - 1], e[ipk], e[ipk + 1]
        den = y0 - 2 * y1 + y2
        if abs(den) > 1e-30:
            dd = float(np.clip(0.5 * (y0 - y2) / den, -0.5, 0.5))
            tp_i = 1.0 / (f[ipk] + dd * df)
    # ── R6.19：谱峰贴带边 ⇒ **不发布 Tp** ────────────────────────────
    # 谱峰落在第一个/最后一个频点上时，1/f 给出的只是**带边值**：
    #   高频边 → Tp = 1/fmax = 2.0 s（现场多次出现 2.20/2.22 s）
    #   低频边 → Tp = 1/fmin = 33.3 s（2026-11-21 会话实测中位就是 33.33 s）
    # 两种都是“没找到真峰”的无信息输出，比报 NaN 更误导（CV 看起来还不大）。
    # 因此贴边时把 tp_s/tp_s_interp 置 NaN，原值另存 `tp_raw_s` 供诊断。
    tp_raw_s = float(tp)
    tp_raw_i = float(tp_i)
    tp, tp_i, tp_edge = _gate_tp(tp, tp_i, ipk, nf, tp_edge_bins, tp_edge_gate)
    # 双带报峰（R3.6 附录 A）：双峰谱下全带 argmax 会在两峰间跳（定义歧义）
    # R3.8：带内 argmax + 抛物线峰位插值（df 已知，突破 bin 级分辨率）
    _band_sw = (f >= 0.035) & (f <= 0.070)
    _band_wd = (f > 0.070) & (f <= 0.300)
    tp_sw_raw, _edge_sw = _parab_tp(f, e, _band_sw, df, tp_edge_bins)
    tp_wd_raw, _edge_wd = _parab_tp(f, e, _band_wd, df, tp_edge_bins)
    # R6.19：分带峰贴各自带的边时同样不发布（与全带同一套判据）
    _gate = bool(tp_edge_gate)
    tp_sw = (float("nan") if (_gate and _edge_sw) else tp_sw_raw)
    tp_wd = (float("nan") if (_gate and _edge_wd) else tp_wd_raw)
    # R3.7：自适应带边界（以第一遍全带 Hm0 估 Tp1，tp_auto 同式 5.1√Hs）
    hw = float(band_halfwidth)
    tp_sw_a, tp_wd_a = float("nan"), float("nan")
    band_used = "fixed"
    tp1_est = float("nan")
    if single_tp:
        # 单 Tp 口径：只报全带 argmax（tp_s）与抛物线插值（tp_s_interp），
        # 双带与自适应带全部跳过（CSV 里对应字段保持 NaN）。
        tp_sw, tp_wd = float("nan"), float("nan")
        band_used = "single"
    elif band_adaptive and m0 > 1e-12 and hm0 == hm0 and hm0 > 0.0:
        hs_est = min(5.0, max(0.3, hm0))          # clamp 防冷启动发散
        tp1_est = 5.1 * math.sqrt(hs_est)
        fp1 = 1.0 / tp1_est
        fp2 = fp1 / float(tp_ratio)
        wd_lo, wd_hi = fp1 / hw, fp1 * hw          # 风浪带
        sw_lo, sw_hi = fp2 / hw, fp2 * hw          # 涌浪带
        sw_lo = max(sw_lo, fmin)
        wd_hi = min(wd_hi, fmax)
        if wd_lo < wd_hi and sw_lo < sw_hi and wd_lo > sw_hi:
            _bsw = (f >= sw_lo) & (f <= sw_hi)
            _bwd = (f >= wd_lo) & (f <= wd_hi)
            if _bsw.any():
                _v, _e = _parab_tp(f, e, _bsw, df, tp_edge_bins)
                tp_sw_a = float("nan") if (_gate and _e) else _v
            if _bwd.any():
                _v, _e = _parab_tp(f, e, _bwd, df, tp_edge_bins)
                tp_wd_a = float("nan") if (_gate and _e) else _v
            band_used = "adaptive"
        else:
            # 重叠/未启用：回退固定带，业务字段 _a 拷入固定带值（不落空）
            tp_sw_a, tp_wd_a = tp_sw, tp_wd
            band_used = "fixed_overlap_fallback"

    # σ_θ：跨窗 bootstrap —— R3.6 附录 A：用 **5 Hz × 90 s** 的 Stage A 数据
    # （1 Hz × 120 s 每段不足 40 点，实测给出 34.6°/69.3° 的荒谬值）
    # R5.9：sigma_enable=False 时整段跳过（约占整体耗时 90%），sigma_deg 发 NaN。
    # 本轮只要主浪向，不需要不确定度。
    sigma = float("nan") if not sigma_enable else float("inf")
    K = max(2, int(sigma_windows)) if sigma_enable else 0
    nA = int(tA.size)
    seg = (nA // K) if K > 0 else 0
    # R6.22：σ_θ 降频——未到期则复用上轮值（σ 是分钟量级的慢变量，且只是
    # 不确定度诊断量）。_sig_reused 只作诊断留痕。
    _sig_reused = False
    _sig_iv = max(0.0, float(sigma_min_interval_sec))
    if sigma_enable and _sig_iv > 0.0:
        _ct = _SIGMA_CACHE.get("t")
        _cv = _SIGMA_CACHE.get("sigma")
        if _ct is not None and _cv is not None and np.isfinite(float(_cv)):
            _age = float(t_raw[-1]) - float(_ct)
            if 0.0 <= _age <= _sig_iv:
                sigma = float(_cv)
                _sig_reused = True
    if sigma_enable and not _sig_reused and seg >= 24:
        est = []
        for k in range(K):
            sl = slice(k * seg, (k + 1) * seg)
            ts, xs, ys, zs = tA[sl], xA[sl], yA[sl], zA[sl]
            if ts.size < 24 or (ts[-1] - ts[0]) < 10.0:
                continue
            zz_k = float(zs.dot(zs))
            if zz_k <= 1e-18:
                continue

            def rss_k(thd, _t=ts, _x=xs, _y=ys, _z=zs):
                return _design(_t, _x, _y, _z, math.radians(thd), om_log, ks_log)[0]

            cv = _map_angles(rss_k, thetas)
            if not np.all(np.isfinite(cv)):
                continue
            ik = int(np.argmin(cv))
            e_k, _ = _refine_angle(rss_k, float(thetas[ik]), float(step),
                                   max(float(golden_tol_deg), 0.2),
                                   float(fine_scan_halfwidth_deg),
                                   float(fine_scan_step_deg), _map_angles)
            est.append(float(e_k) % _span)
        if len(est) >= 2:
            # 周期角标准差：先解卷绕到 θ̂ 附近（用 _span/2 作半周期）
            _half = 0.5 * _span
            dd = (np.asarray(est) - th_hat + _half) % _span - _half
            _sd = float(np.std(dd, ddof=1))
            floor = max(float(golden_tol_deg), 1e-3) * 3.0 / math.sqrt(len(est))
            sigma = max(_sd, floor)
            # 只在算出有效值时写缓存，避免把 NaN/inf 记进去
            if np.isfinite(sigma):
                _SIGMA_CACHE["t"] = float(t_raw[-1])
                _SIGMA_CACHE["sigma"] = float(sigma)

    # R3.9：诊断字段（自举互证用；不进 ROS 消息）——Stage B 线性系数与频率网格
    out["a_coef"] = a
    out["b_coef"] = b
    out["f_line"] = f
    out["model_snapshot"] = {
        "dir_deg": float(th_hat),
        "f_line": np.array(f, dtype=np.float64, copy=True),
        "a_coef": np.array(a, dtype=np.float64, copy=True),
        "b_coef": np.array(b, dtype=np.float64, copy=True),
        "time_origin_sec": float(t_raw[0]),
        "window_start_sec": float(t_raw[0]),
        "window_end_sec": float(t_raw[-1]),
    }
    out.update(dir_deg=th_hat, sigma_deg=sigma, hm0_m=hm0, tp_s=tp,
               tp_s_interp=tp_i, tm01_s=tm01, tp_swell_s=tp_sw, tp_wind_s=tp_wd,
               tp_swell_a=tp_sw_a, tp_wind_a=tp_wd_a,
               tp_swell_fix=tp_sw, tp_wind_fix=tp_wd,
               band_used=band_used, tp1_est=tp1_est,
               rss_norm=rss_norm, valid=True)
    # R6.19：贴边门控留痕（tp_s 可能已被置 NaN，原值在 tp_raw_s）
    out["tp_raw_s"] = float(tp_raw_s)
    out["tp_edge"] = str(tp_edge)
    out["n_freq"] = int(nf)
    # R6.15：静态面去除的诊断留痕（可用于在线健康度监控）
    out["static"] = _static_info
    out["var_obs"] = float(var_obs)
    out["m0_used"] = float(m0)
    out["m0_spec"] = float(m0_spec)
    out["sigma_reused"] = bool(_sig_reused)
    return out


# ─────────────────────── 离线自测（8 项） ───────────────────────
def _synth(theta_deg=45.0, tp_peak=10.0, hs=1.0, fs=10.0, dur=120.0,
           n_pts=4, L=2.0, seed=0, noise_frac=0.0):
    rng = np.random.RandomState(seed)
    n_frm = int(dur * fs)
    th = math.radians(theta_deg)
    per_var = (hs / 4.0) ** 2 / 12.0
    comp = []
    # R3.7：次峰改为 tp_peak*2（低频涌浪），对齐生成器 Ochi tp_ratio=2 语义
    # （tp_auto 下 Tp1=5.1√Hs 风浪、Tp2=2Tp1 涌浪）；能量占比仍 0.65/0.35
    for tp, _frac in ((tp_peak, 0.65), (tp_peak * 2.0, 0.35)):
        amp = math.sqrt(2.0 * per_var)
        for _ in range(6):
            om = 2 * math.pi / tp * rng.uniform(0.9, 1.1)
            comp.append((om, om * om / G, amp, rng.uniform(0, 2 * math.pi)))
    rows = []
    half = 0.5 * L
    for frm in range(n_frm):
        tf = frm / fs
        px = rng.uniform(-half, half, n_pts)
        py = rng.uniform(-half, half, n_pts)
        for i in range(n_pts):
            zz = 0.0
            for om, k, a, ph0 in comp:
                zz += a * math.cos(om * tf - k * (px[i] * math.cos(th) + py[i] * math.sin(th)) + ph0)
            if noise_frac > 0:
                zz += rng.randn() * noise_frac * hs
            rows.append((tf, px[i], py[i], zz))
    return np.asarray(rows)


if __name__ == "__main__":
    import time as _time

    print("=== 1) Hm0 无偏性（5 档，1Hz×120s，解析归一，无标定常数）===")
    print("%-6s %6s %8s %8s %8s %8s %8s %7s" % (
        "Hs", "Tp", "θ̂", "Hm0", "err%", "Tp_LSE", "Tm01", "ms"))
    for hs, tp in ((4.0, 10.0), (3.0, 9.0), (2.0, 8.0), (1.0, 6.5), (0.5, 5.0)):
        smp = _synth(45.0, tp, hs, seed=101)
        t0 = _time.perf_counter()
        r = estimate_lse_spectrum(smp)
        ms = (_time.perf_counter() - t0) * 1e3
        print("%-6.1f %6.1f %8.3f %8.3f %+8.1f %8.2f %8.2f %7.1f" % (
            hs, tp, r["dir_deg"], r["hm0_m"], (r["hm0_m"] / hs - 1) * 100,
            r["tp_s"], r["tm01_s"], ms))

    print("=== 2) θ 在 1 Hz 块平均下的精度 ===")
    for th in (0.0, 30.0, 45.0, 90.0, 135.0):
        r = estimate_lse_spectrum(_synth(th, 10.0, 2.0, seed=7))
        print("  真值 %5.1f° → %6.2f°  Δ=%+5.2f°  σ=%.3f°" % (
            th, r["dir_deg"], r["dir_deg"] - th, r["sigma_deg"]))

    print("=== 3) 噪声拒绝 ===")
    r = estimate_lse_spectrum(_synth(45.0, 10.0, 2.0, seed=3, noise_frac=0.6))
    print("  高噪: rss=%.3f valid=%s（应 invalid 或 rss>0.5）" % (r["rss_norm"], r["valid"]))

    print("=== 4) k 自洽（Hm0_lse / Hm0_4σ，后者用时间序列 4σ 反推）===")
    smp = _synth(45.0, 10.0, 2.0, seed=55)
    r = estimate_lse_spectrum(smp)
    z = smp[:, 3]
    hs_4sig = 4.0 * float(np.std(z))
    print("  Hm0_lse=%.3f  4σ(样本)=%.3f  k=%.3f" % (
        r["hm0_m"], hs_4sig, r["hm0_m"] / hs_4sig))

    print("=== 5) taper 消融（Hann vs 无窗）===")
    smp = _synth(45.0, 10.0, 2.0, seed=77)
    rh = estimate_lse_spectrum(smp, taper="hann")
    rn = estimate_lse_spectrum(smp, taper="none")
    print("  Hann: Hm0=%.3f (%+.1f%%)   none: Hm0=%.3f (%+.1f%%)" % (
        rh["hm0_m"], (rh["hm0_m"] / 2 - 1) * 100, rn["hm0_m"], (rn["hm0_m"] / 2 - 1) * 100))

    print("=== 6) R3.7 自适应带边界：tp_auto 三档全命中 ===")
    for hs in (2.0, 1.0, 0.5):
        tp1 = 5.1 * math.sqrt(hs)
        smp = _synth(45.0, tp1, hs, seed=11)
        r = estimate_lse_spectrum(smp, window_sec=300.0)
        print("  Hs=%.1f (Tp1=%.2f/Tp2=%.2f): wind_a=%.2f(e%+.2f) swell_a=%.2f(e%+.2f)"
              "  band=%s tp1_est=%.2f" % (
                  hs, tp1, 2 * tp1, r["tp_wind_a"], r["tp_wind_a"] - tp1,
                  r["tp_swell_a"], r["tp_swell_a"] - 2 * tp1,
                  r["band_used"], r["tp1_est"]))

    print("=== 7) 回退逻辑：band_adaptive=False 与 两带重叠 ===")
    smp = _synth(45.0, 7.21, 2.0, seed=12)
    r0 = estimate_lse_spectrum(smp, window_sec=300.0, band_adaptive=False)
    r1 = estimate_lse_spectrum(smp, window_sec=300.0, tp_ratio=1.2)
    print("  fixed:  band=%s wind_fix=%.2f swell_fix=%.2f" % (
        r0["band_used"], r0["tp_wind_fix"], r0["tp_swell_fix"]))
    print("  overlap(tp_ratio=1.2): band=%s（应回退 fixed*）" % r1["band_used"])

    print("=== 8) R3.8 分带峰位插值：三档精度（|e| ≤ 0.5 bin 目标）===")
    df8 = 1.0 / 300.0
    for hs in (2.0, 1.0, 0.5):
        tp1 = 5.1 * math.sqrt(hs)
        smp = _synth(45.0, tp1, hs, seed=11)
        r = estimate_lse_spectrum(smp, window_sec=300.0)
        print("  Hs=%.1f: wind_a=%.3f(e%+.3f=%.2fbin) swell_a=%.3f(e%+.3f=%.2fbin)" % (
            hs, r["tp_wind_a"], r["tp_wind_a"] - tp1, (r["tp_wind_a"] - tp1) / (tp1 ** 2 * df8),
            r["tp_swell_a"], r["tp_swell_a"] - 2 * tp1, (r["tp_swell_a"] - 2 * tp1) / ((2 * tp1) ** 2 * df8)))

    print("=== 9) R3.8 两段式扫描 vs 全扫描：θ 差与耗时 ===")
    import time as _time
    smp = _synth(45.0, 7.21, 2.0, seed=21)
    t0 = _time.perf_counter()
    ra = estimate_lse_spectrum(smp, window_sec=300.0, scan_coarse_decim=1)
    t1 = (_time.perf_counter() - t0) * 1e3
    t0 = _time.perf_counter()
    rb = estimate_lse_spectrum(smp, window_sec=300.0, scan_coarse_decim=2)
    t2 = (_time.perf_counter() - t0) * 1e3
    print("  全扫描: θ=%.3f %.0f ms | 两段式: θ=%.3f %.0f ms | Δθ=%.3f° 加速=%.2fx" % (
        ra["dir_deg"], t1, rb["dir_deg"], t2, abs(ra["dir_deg"] - rb["dir_deg"]), t1 / max(t2, 1e-9)))
