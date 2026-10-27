#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R3.5：LSE 联合测向（少量空间点 × 长时间帧，单参数 θ 共享）。

核心思想（用户 v32.9 方案）：
- 观测：窗内全部原始点样本 (t, x, y, z)，4 点/帧 × 10 Hz × 90 s ≈ 3600 个样本；
- 模型：z(t,x,y) = Σ_j [a_j cos(ω_j t - k_j (x cosθ + y sinθ)) + b_j sin(…)]，
        k_j = ω_j²/g（深水色散）；对给定 θ 是线性 LS（闭式）；
- 方向：使 RSS(θ) 最小的 θ（三段式搜索：粗扫 → 抛物线 → 黄金分割）；
- 精度：物理孔径定无偏下限（域内相位差 2πL/λ），时间累积（观测数）定精度。

本模块不依赖 ROS，可离线单测。
"""
import math

import numpy as np

G = 9.81


def _design(t, x, y, z, theta_rad, omegas, ks):
    """构造设计矩阵并求线性 LS 的 RSS。

    返回 (rss, coef_norm)：coef_norm = ||coef||²，用于归一化 σ_θ（不同 θ 的
    残差尺度可比）。
    """
    s = x * math.cos(theta_rad) + y * math.sin(theta_rad)
    ph = t[:, None] * omegas[None, :] - s[:, None] * ks[None, :]
    A = np.empty((t.size, 2 * omegas.size), dtype=np.float64)
    A[:, 0::2] = np.cos(ph)
    A[:, 1::2] = np.sin(ph)
    try:
        coef, *_ = np.linalg.lstsq(A, z, rcond=None)
    except np.linalg.LinAlgError:
        return float("inf"), 0.0
    res = z - A.dot(coef)
    rss = float(res.dot(res))
    return rss, float(coef.dot(coef))


def _rss_curve(t, x, y, z, thetas_deg, omegas, ks):
    return np.array([_design(t, x, y, z, math.radians(float(th)), omegas, ks)[0]
                     for th in thetas_deg], dtype=float)


def _parabolic_vertex(ys, step):
    """三点抛物线顶点偏移（相对中点，单位与 step 同）。"""
    if ys.size != 3 or not np.all(np.isfinite(ys)):
        return 0.0
    y0, y1, y2 = ys
    den = (y0 - 2.0 * y1 + y2)
    if abs(den) < 1e-30:
        return 0.0
    d = 0.5 * (y0 - y2) / den
    return float(np.clip(d, -1.0, 1.0) * step)


def _golden(f, lo, hi, tol):
    """黄金分割最小化（f 接受标量、返回 RSS）。"""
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


def estimate_dir_lse(samples, window_sec=90.0, fmin=0.03, fmax=0.50, nfreq=48,
                     scan_step_deg=3.0, golden_tol_deg=0.1, rss_invalid=0.9,
                     max_samples=4000):
    """LSE 联合测向。

    samples : (N,4) float array，列 = (t_sec, x, y, z)
    返回 dict: dir_deg, rss_norm, sigma_deg, n_samples, span_sec, n_freq, valid
    """
    out = dict(dir_deg=float("nan"), rss_norm=float("nan"), sigma_deg=float("nan"),
               n_samples=0, span_sec=0.0, n_freq=int(nfreq), valid=False)
    if samples is None:
        return out
    s = np.asarray(samples, dtype=np.float64)
    if s.ndim != 2 or s.shape[1] < 4 or s.shape[0] < 64:
        return out
    # 时间窗裁剪（相对窗末）
    t_all = s[:, 0]
    t_end = float(t_all[-1])
    keep = t_all >= (t_end - float(window_sec))
    s = s[keep]
    if s.shape[0] < 64:
        return out
    # 样本上限（等间隔抽稀，保时序结构）
    if s.shape[0] > max_samples:
        idx = np.linspace(0, s.shape[0] - 1, max_samples).astype(int)
        s = s[idx]
    t = s[:, 0] - s[0, 0]
    x, y, z = s[:, 1], s[:, 2], s[:, 3]
    finite = np.isfinite(t) & np.isfinite(x) & np.isfinite(y) & np.isfinite(z)
    t, x, y, z = t[finite], x[finite], y[finite], z[finite]
    n = int(t.size)
    out["n_samples"] = n
    out["span_sec"] = float(t[-1] - t[0]) if n > 1 else 0.0
    if n < 64 or out["span_sec"] < min(20.0, 0.5 * window_sec):
        return out
    z_energy = float(z.dot(z))
    if z_energy <= 1e-18:
        return out
    omegas = 2.0 * math.pi * np.geomspace(fmin, fmax, int(nfreq))
    ks = (omegas * omegas) / G

    def rss_at(th_deg):
        return _design(t, x, y, z, math.radians(th_deg), omegas, ks)[0]

    # 粗扫：全样本 + 全频率仓（实测：把仓数减到 J/4（间距 50%）会让 RSS 面严重畸变、
    # 锁定错盆地并产生 ~9° 系统偏差；全仓粗扫 ~0.6s，10s 节流下余量充足）
    thetas = np.arange(0.0, 180.0, float(scan_step_deg))
    curve = _rss_curve(t, x, y, z, thetas, omegas, ks)
    if not np.all(np.isfinite(curve)):
        return out
    i0 = int(np.argmin(curve))
    # 2) 抛物线插值（周期边界内的三点）
    ia = max(0, i0 - 1)
    ib = min(thetas.size - 1, i0 + 1)
    if ib - ia == 2:
        d = _parabolic_vertex(curve[ia:ib + 1], float(scan_step_deg))
    else:
        d = 0.0
    th0 = float(thetas[i0] + d)
    _span = 1.5 * float(scan_step_deg)
    lo, hi = th0 - _span, th0 + _span
    th_hat, rss_min = _golden(rss_at, lo, hi, float(golden_tol_deg))
    th_hat = float(th_hat) % 180.0
    rss_norm = float(rss_min / z_energy)

    # 4) σ_θ：子窗 bootstrap（把窗分 K 段各自细化，取跨段标准差）
    #    比 RSS 曲率更稳健：平坦/多极小面下曲率公式会给出荒谬值
    sigma = float("inf")
    K = 6
    sub = n // K
    if sub >= 128:
        est = []
        for k in range(K):
            sl = slice(k * sub, (k + 1) * sub)
            ts_, xs_, ys_, zs_ = t[sl], x[sl], y[sl], z[sl]
            if ts_[-1] - ts_[0] < 8.0:
                continue
            f_k = lambda th, _t=ts_, _x=xs_, _y=ys_, _z=zs_: _design(
                _t, _x, _y, _z, math.radians(th), omegas, ks)[0]
            # 每段先粗扫（全 0..180，3° 步）避免落入错误盆地，再局部细化
            _th_k = np.arange(0.0, 180.0, 3.0)
            _cv_k = _rss_curve(ts_, xs_, ys_, zs_, _th_k, omegas, ks)
            _i_k = int(np.argmin(_cv_k))
            e_k, _ = _golden(f_k, float(_th_k[_i_k]) - 3.0,
                             float(_th_k[_i_k]) + 3.0,
                             max(float(golden_tol_deg), 0.2))
            est.append(float(e_k) % 180.0)
        if len(est) >= 4:
            est = np.asarray(est)
            # 周期角标准差：先解卷绕到 θ̂ 附近
            dd = (est - th_hat + 90.0) % 180.0 - 90.0
            _sd = float(np.std(dd, ddof=1))
            # 下限保护：估计器自身分辨力（黄金容差 × 量化）× 段数折算
            _floor = max(float(golden_tol_deg), 1e-3) * 3.0 / math.sqrt(len(est))
            sigma = max(_sd, _floor)
    out.update(dir_deg=th_hat, rss_norm=rss_norm,
               sigma_deg=sigma, valid=bool(rss_norm <= rss_invalid))
    return out
    rss_norm = float(rss_min / z_energy)
    # 4) σ_θ：归一化 RSS 曲率 + 有效样本数
    #    RSS_norm(θ) ≈ RSS*_norm + (θ-θ̂)²/σ²   ⇒  σ = sqrt(2·Δnorm/RSS''_norm)
    #    再按有效独立样本数折算（同点重复测量按 10 Hz 相关长度折算为 n_eff）
    h = max(float(golden_tol_deg), 0.2)

    def rss_norm_at(th_deg):
        return rss_at(th_deg) / z_energy

    r_p = rss_norm_at((th_hat + h) % 180.0)
    r_m = rss_norm_at((th_hat - h) % 180.0)
    r_0 = rss_norm_at(th_hat)
    d2 = (r_p - 2.0 * r_0 + r_m) / (h * h)
    sigma = math.sqrt(2.0 * r_0 / d2) if d2 > 1e-30 else float("inf")
    # σ 是"单个独立样本"下的曲率尺度；除以 sqrt(n_eff) 才是估计量的不确定度
    n_eff = max(1.0, float(n) / 10.0)   # 10 Hz 相邻样本强相关，按 ~1 Hz 独立计
    sigma_eff = sigma / math.sqrt(n_eff)
    out.update(dir_deg=th_hat, rss_norm=rss_norm,
               sigma_deg=float(sigma_eff), valid=bool(rss_norm <= rss_invalid))
    return out


# ─────────────────────────── 离线自测 ───────────────────────────
def _synth(theta_deg=45.0, tp_peak=10.0, hs=1.0, n_pts=4, L=2.0,
           dur=90.0, fs=10.0, seed=0):
    """合成 Ochi 双峰波面，按**真实几何**采样：每帧 n_pts 个随机撒点。

    真实生成器 N_PTS=4 且每帧位置随机 → 空间采样点随帧变化，这正是
    LSE 可辨识方向的来源（固定四角阵列对平面波有 90° 简并）。
    """
    rng = np.random.RandomState(seed)
    n_frm = int(dur * fs)
    th = math.radians(theta_deg)
    # 分量表（Ochi 双峰：涌浪 tp_peak、风浪 tp_peak/2，能量比 0.35）
    comp = []
    for tp, frac in ((tp_peak, 0.65), (tp_peak / 2.0, 0.35)):
        amp = math.sqrt(2.0 * frac) * hs / 4.0
        for _ in range(6):
            om = 2 * math.pi / tp * rng.uniform(0.85, 1.15)
            comp.append((om, om * om / G, amp * rng.uniform(0.6, 1.0),
                         rng.uniform(0, 2 * math.pi)))
    rows = []
    half = 0.5 * L
    for f in range(n_frm):
        t_f = f / fs
        px = rng.uniform(-half, half, n_pts)
        py = rng.uniform(-half, half, n_pts)
        for i in range(n_pts):
            z = 0.0
            for om, k, a, ph0 in comp:
                z += a * math.cos(om * t_f - k * (px[i] * math.cos(th) + py[i] * math.sin(th)) + ph0)
            z += rng.randn() * 0.01 * hs
            rows.append((t_f, px[i], py[i], z))
    return np.asarray(rows, dtype=np.float64)


if __name__ == "__main__":
    import time
    print("=== 单测 1：45° 恢复性（4 点 × 2m × 90s @10Hz）===")
    for hs in (4.0, 2.0, 0.5):
        samp = _synth(45.0, 10.0, hs, seed=42)
        t0 = time.perf_counter()
        r = estimate_dir_lse(samp)
        dt = (time.perf_counter() - t0) * 1e3
        print("Hs=%.1f  θ̂=%.2f°  σ=%.2f°  rss=%.3f  n=%d  span=%.1fs  %.0f ms" % (
            hs, r["dir_deg"], r["sigma_deg"], r["rss_norm"], r["n_samples"],
            r["span_sec"], dt))
    print("=== 单测 2：随机噪声拒绝 ===")
    rng = np.random.RandomState(7)
    samp = _synth(45.0, 10.0, 1.0, seed=1).copy()
    samp[:, 3] = rng.randn(samp.shape[0]) * 0.5
    r = estimate_dir_lse(samp)
    print("噪声 → θ̂=%.1f°  rss=%.3f  valid=%s（应 rss>0.9 / invalid）" % (
        r["dir_deg"], r["rss_norm"], r["valid"]))
    print("=== 单测 3：λ_g 依赖（长波应给出更大 σ）===")
    for tp in (20.0, 10.0, 5.0, 3.0):
        samp = _synth(45.0, tp, 2.0, seed=11)
        r = estimate_dir_lse(samp)
        lam = 1.56 * tp * tp
        print("Tp=%4.1fs λ_g=%5.1fm 相位差=%.1f°  θ̂=%6.2f°  σ=%.2f°" % (
            tp, lam, 360.0 * 2.0 / lam, r["dir_deg"], r["sigma_deg"]))
    print("=== 单测 4：多方向恢复 ===")
    for th in (0.0, 30.0, 60.0, 90.0, 135.0):
        r = estimate_dir_lse(_synth(th, 10.0, 2.0, seed=5))
        print("真值 %5.1f° → θ̂=%6.2f°  Δ=%+.2f°" % (th, r["dir_deg"], r["dir_deg"] - th))
