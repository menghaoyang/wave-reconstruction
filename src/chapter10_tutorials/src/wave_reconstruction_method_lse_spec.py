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


def _build_basis(t, u, z, omegas, ks, weights):
    """构造加权相位基 Gram 量（对给定方向 u = x cosθ + y sinθ）。

    返回 (Gcc, Gss, Gcs, Ctz, Stz, n, sumw2)
    """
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


def _parab_tp(f, e, mask, df):
    """R3.8：带内 argmax + 抛物线峰位插值（tp = 1/(f_ipk + δ·df)，δ clamp ±0.5）。"""
    idx = np.where(mask)[0]
    if idx.size == 0:
        return float("nan")
    ipk = int(idx[int(np.argmax(e[idx]))])
    tp = 1.0 / f[ipk]
    if idx[0] < ipk < idx[-1] and e[ipk] > 0:
        y0, y1, y2 = e[ipk - 1], e[ipk], e[ipk + 1]
        den = y0 - 2.0 * y1 + y2
        if abs(den) > 1e-30:
            dd = float(np.clip(0.5 * (y0 - y2) / den, -0.5, 0.5))
            tp = 1.0 / (f[ipk] + dd * df)
    return tp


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


def estimate_lse_spectrum(samples, window_sec=120.0, decim_hz=1.0,
                          fmin=0.03, fmax=0.50, taper="hann",
                          scan_step_deg=3.0, golden_tol_deg=0.1,
                          rss_invalid=0.6, sigma_windows=5,
                          dir_decim_hz=5.0, dir_window_sec=90.0,
                          tp_ratio=2.0, band_halfwidth=1.35, band_adaptive=True,
                          scan_coarse_decim=3, sigma_enable=True):
    """LSE 一体化：方向 + Hm0 + Tp + Tm01。

    R3.7：自适应双带边界——生成器 tp_auto=True 使 Tp1=5.1√Hs 随 Hs 变，固定带
    （0.035–0.07/0.07–0.30 Hz）只在 Hs≥3 匹配。以第一遍全带 Hm0 估 Tp1_est
    （tp_auto 同式），带中心 fp1=1/Tp1、fp2=fp1/tp_ratio，半宽 band_halfwidth；
    两带重叠或 band_adaptive=False 时回退固定带（band_used 留痕）。"""
    out = dict(dir_deg=float("nan"), sigma_deg=float("nan"), hm0_m=float("nan"),
               tp_s=float("nan"), tp_s_interp=float("nan"), tm01_s=float("nan"),
               tp_swell_s=float("nan"), tp_wind_s=float("nan"),
               tp_swell_a=float("nan"), tp_wind_a=float("nan"),
               tp_swell_fix=float("nan"), tp_wind_fix=float("nan"),
               band_used="none", tp1_est=float("nan"),
               rss_norm=float("nan"), n_samples=0, span_sec=0.0, valid=False,
               model_snapshot=None)
    if samples is None:
        return out
    s = np.asarray(samples, dtype=np.float64)
    if s.ndim != 2 or s.shape[1] < 4:
        return out
    t_end = float(np.nanmax(s[:, 0]))
    s = s[s[:, 0] >= (t_end - float(window_sec))]
    blk = _blocks_mean(s, decim_hz)
    if blk is None or blk.shape[0] < 32:
        return out
    t_raw = blk[:, 0]
    x, y, z = blk[:, 1], blk[:, 2], blk[:, 3]
    n = int(t_raw.size)
    span = float(t_raw[-1] - t_raw[0])
    out["n_samples"] = n
    out["span_sec"] = span
    if n < 32 or span < 20.0:
        return out
    t = t_raw - t_raw[0]
    zz = float(z.dot(z))
    if zz <= 1e-18:
        return out

    # 正交频率网格 df = 1/T（T 用实际跨度）
    df = 1.0 / max(span, 1e-6)
    nf = int(math.floor((fmax - fmin) / df)) + 1
    nf = max(8, min(nf, 512))
    f = fmin + df * np.arange(nf)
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
        return out
    _t_a = _blk_a[:, 0]
    _sel_a = _t_a >= (float(np.nanmax(_t_a)) - float(dir_window_sec))
    _blk_a = _blk_a[_sel_a]
    if _blk_a.shape[0] < 64:
        return out
    tA = _blk_a[:, 0] - _blk_a[:, 0][0]
    xA, yA, zA = _blk_a[:, 1], _blk_a[:, 2], _blk_a[:, 3]
    zzA = float(zA.dot(zA))
    if zzA <= 1e-18:
        return out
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

    thetas = np.arange(0.0, 180.0, float(scan_step_deg))
    curve = np.array([rss_coarse(th) for th in thetas])
    if not np.all(np.isfinite(curve)):
        return out
    i0 = int(np.argmin(curve))
    d = 0.0
    if 0 < i0 < thetas.size - 1:
        y0, y1, y2 = curve[i0 - 1], curve[i0], curve[i0 + 1]
        den = y0 - 2 * y1 + y2
        if abs(den) > 1e-30:
            d = float(np.clip(0.5 * (y0 - y2) / den, -1, 1)) * float(scan_step_deg)
    th0 = float(thetas[i0] + d)
    th_hat, rss_min = _golden(rss_log, th0 - 1.5 * scan_step_deg,
                              th0 + 1.5 * scan_step_deg, float(golden_tol_deg))
    th_hat %= 180.0
    rss_norm = float(rss_min / zzA)
    if rss_norm > rss_invalid:
        return out

    # ── Stage B：在 th_hat 处用 df=1/T 正交网格 + Hann WLS 求谱矩（Hm0/Tp/Tm01）──
    th = math.radians(th_hat)
    u = x * math.cos(th) + y * math.sin(th)
    Gcc, Gss, Gcs, Ctz, Stz = _build_basis(t, u, z, omegas, ks, w)
    _, ab = _coef_and_rss(Gcc, Gss, Gcs, Ctz, Stz, zz)
    if ab is None:
        return out
    a, b = ab
    e = 0.5 * (a * a + b * b)          # 已含 1/U 归一（w 已除 sqrt(U)）
    m0 = float(e.sum())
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
    # 双带报峰（R3.6 附录 A）：双峰谱下全带 argmax 会在两峰间跳（定义歧义）
    # R3.8：带内 argmax + 抛物线峰位插值（df 已知，突破 bin 级分辨率）
    _band_sw = (f >= 0.035) & (f <= 0.070)
    _band_wd = (f > 0.070) & (f <= 0.300)
    tp_sw = _parab_tp(f, e, _band_sw, df)
    tp_wd = _parab_tp(f, e, _band_wd, df)
    # R3.7：自适应带边界（以第一遍全带 Hm0 估 Tp1，tp_auto 同式 5.1√Hs）
    hw = float(band_halfwidth)
    tp_sw_a, tp_wd_a = float("nan"), float("nan")
    band_used = "fixed"
    tp1_est = float("nan")
    if band_adaptive and m0 > 1e-12 and hm0 == hm0 and hm0 > 0.0:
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
                tp_sw_a = _parab_tp(f, e, _bsw, df)
            if _bwd.any():
                tp_wd_a = _parab_tp(f, e, _bwd, df)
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
    if sigma_enable and seg >= 24:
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

            cv = np.array([rss_k(thh) for thh in thetas])
            if not np.all(np.isfinite(cv)):
                continue
            ik = int(np.argmin(cv))
            e_k, _ = _golden(rss_k, float(thetas[ik]) - 3.0, float(thetas[ik]) + 3.0,
                             max(float(golden_tol_deg), 0.2))
            est.append(float(e_k) % 180.0)
        if len(est) >= 2:
            dd = (np.asarray(est) - th_hat + 90.0) % 180.0 - 90.0
            _sd = float(np.std(dd, ddof=1))
            floor = max(float(golden_tol_deg), 1e-3) * 3.0 / math.sqrt(len(est))
            sigma = max(_sd, floor)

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
