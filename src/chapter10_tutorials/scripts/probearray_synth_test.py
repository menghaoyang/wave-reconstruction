#!/usr/bin/env python3
"""探针阵列互相关测向可行性合成测试（2026-10-19）。

背景：R2.8/2.9/2.10 三轮在线 probe_dir 恒冻结 7.0°。本测试以生成端真值分量
合成 12×12 探针盒 z 时间序列（9 m 域、10Hz 与 3.5Hz 两种采样），用
「探针对互相关时滞 + (θ,c) 网格最小二乘」同一原理验证方法可行性。

结论：9 m 域、10Hz/3.5Hz 采样下 5°/45°/90° 全部准确识别（误差 ≤1°）——
原理可行；在线冻结是实现层问题（探针序列有效采样率/自适应基线/门限）。
"""
import numpy as np

PER = np.array([5.90, 7.68, 8.63, 9.45, 10.28, 11.31, 13.69, 17.67, 19.94, 22.71])
AMP = np.full(10, 0.447)
W = 2*np.pi/PER
K = W**2/9.81


def synth_probes(theta_deg, rate, dur=300.0, side=9.0, n=12, seed=42):
    g = np.linspace(-side/2, side/2, n)
    X, Y = np.meshgrid(g, g)
    px, py = X.ravel(), Y.ravel()
    t = np.arange(0, dur, 1.0/rate)
    th = np.radians(theta_deg)
    ph = np.random.default_rng(seed).uniform(0, 2*np.pi, 10)
    tc = t.reshape(-1, 1)
    Z = np.zeros((t.size, px.size))
    for j in range(10):
        phase_j = ((K[j]*np.cos(th))*px + (K[j]*np.sin(th))*py).reshape(1, -1)
        Z += AMP[j]*np.sin(W[j]*tc - phase_j + ph[j])
    return t, np.column_stack([px, py]), Z


def pair_lags(t, Z, pos, bl_range=(2.0, 8.0), max_lag=2.0):
    n = pos.shape[0]; out = []
    dt = t[1]-t[0]; lag_n = int(max_lag/dt)
    idx_pairs = [(i, j) for i in range(n) for j in range(i+1, n)]
    rng = np.random.default_rng(7)
    if len(idx_pairs) > 400:
        idx_pairs = [idx_pairs[s] for s in rng.choice(len(idx_pairs), 400, replace=False)]
    for i, j in idx_pairs:
        dx, dy = pos[j]-pos[i]; bl = np.hypot(dx, dy)
        if not (bl_range[0] <= bl <= bl_range[1]):
            continue
        a = Z[:, i] - Z[:, i].mean(); b = Z[:, j] - Z[:, j].mean()
        na, nb = np.sqrt(np.mean(a*a)), np.sqrt(np.mean(b*b))
        if na < 1e-9 or nb < 1e-9:
            continue
        a, b = a/na, b/nb
        best, bestv = 0.0, -2.0
        for L in range(-lag_n, lag_n+1):
            if L >= 0:
                aa, bb = a[L:], b[:len(b)-L] if L else b
            else:
                aa, bb = a[:len(a)+L], b[-L:]
            if len(aa) < 10:
                continue
            v = float(np.mean(aa*bb))
            if v > bestv:
                bestv, best = v, L*dt
        out.append((dx, dy, bl, best, bestv))
    return out


def fit_dir(pairs, c_grid=np.arange(6.0, 40.1, 0.5)):
    taus = np.array([p[3]*abs(p[4]) for p in pairs])
    wts = np.array([abs(p[4]) for p in pairs])
    dxs = np.array([p[0] for p in pairs]); dys = np.array([p[1] for p in pairs])
    best = (None, None, 1e18)
    ths = np.radians(np.arange(0.0, 180.0, 1.0))
    for c in c_grid:
        proj = (dxs*np.cos(ths)[:, None] + dys*np.sin(ths)[:, None])/c
        sw = wts.sum()
        s = (proj*wts*taus).sum(axis=1)/np.maximum((proj*proj*wts).sum(axis=1), 1e-12)
        res = (((taus[None, :]-s[:, None]*proj)**2)*wts).sum(axis=1)/sw
        k = int(np.argmin(res))
        best = min(best, (np.degrees(ths[k]) % 180.0, c, res[k]), key=lambda x: x[2])
    return best


if __name__ == "__main__":
    print("=== 探针阵列互相关测向（合成点云）===")
    for theta in (5.0, 45.0, 90.0):
        for rate in (10.0, 3.5):
            t, pos, Z = synth_probes(theta, rate)
            pairs = pair_lags(t, Z, pos)
            th_hat, c_hat, res = fit_dir(pairs)
            ok = "✓" if min(abs(th_hat-theta), 180-abs(th_hat-theta)) < 5 else "✗ 失败"
            print(f"真值 {theta:5.1f}°  采样 {rate:4.1f}Hz: 估计 {th_hat:6.1f}°  "
                  f"c={c_hat:4.1f}m/s  对数={len(pairs):3d}  {ok}")
