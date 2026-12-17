#!/usr/bin/env python3
"""R6.16 离线实验：LSE Hm0 残余偏差 + Stage-B 条件数。

复现现场采样几何（14 点/帧、0.5 s/帧、40 m×3 m、300 s 窗），并叠加：
  · 残余静态倾斜（现场推定 ≈1.0°）
  · 单点激光测距噪声（现场推定量级 ≈0.044 m）
然后比较：
  A 现行实现（只对 m0 去静态面，频率网格不封顶）
  B 不同分格边长
  C 单点噪声方差扣除
  D 频率网格封顶（治 Stage-B 病态）
  E 静态面同时用于拟合输入 + 网格封顶

用法：python3 tools/exp_lse_hm0_tp.py
"""
import math
import os
import sys

import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(_HERE),
                                "src", "chapter10_tutorials", "src"))

import wave_reconstruction_method_lse_spec as L  # noqa: E402


def make_cloud(hs=0.13, tp=16.0, tilt_deg=1.0, noise=0.044, dur=300.0,
               n_fr=600, n_pts=14, seed=1, th_deg=45.0, fov_x=40.0, fov_y=3.0):
    """方向相干多分量随机波面 + 静态倾斜面 + 单点噪声。"""
    rng = np.random.default_rng(seed)
    th = math.radians(th_deg)
    comps = []
    for _ in range(9):
        f = rng.normal(1.0 / tp, 0.07 / tp)
        om = 2.0 * math.pi * f
        comps.append((om, om * om / 9.81, rng.uniform(0, 2 * math.pi), rng.normal()))
    T, X, Y, Z = [], [], [], []
    for i in range(n_fr):
        tt = i * dur / n_fr
        x = rng.uniform(0.0, fov_x, n_pts)
        y = rng.uniform(0.0, fov_y, n_pts)
        s = x * math.cos(th) + y * math.sin(th)
        T.append(np.full(n_pts, tt))
        X.append(x)
        Y.append(y)
        Z.append(sum(a * np.sin(om * tt - k * s + ph) for om, k, ph, a in comps))
    Z = np.concatenate(Z)
    Z = Z / np.std(Z) * hs / 4.0
    X = np.concatenate(X)
    Y = np.concatenate(Y)
    T = np.concatenate(T)
    Z = Z + math.tan(math.radians(tilt_deg)) * (X - fov_x / 2.0)
    if noise > 0:
        Z = Z + rng.normal(0.0, noise, Z.size)
    return np.column_stack([T + 1.7e9, X, Y, Z])


def run(smp, cell, nf_max=0, static_to_fit=False):
    L._DIR_CACHE["t"] = -1e18
    L._DIR_CACHE["dir_deg"] = None
    kw = dict(window_sec=300.0, static_remove_cell_m=cell,
              dir_cache_enable=False)
    if nf_max:
        kw["nf_max"] = nf_max
    if static_to_fit:
        kw["static_remove_for_fit"] = True
    return L.estimate_lse_spectrum(smp, **kw)


def hdr(t):
    print("\n"+t)
    print("%-28s %9s %9s %8s %8s" % ("配置", "Hm0", "Tp", "dir", "m0/m0_true"))


def show(tag, r, true_m0):
    if not r.get("valid") or r.get("fail"):
        print("%-28s  fail=%s" % (tag, r.get("fail")))
        return
    print("%-28s %9.3f %9.2f %8.1f %8.2f  static=%.0f%% cells=%s"
          % (tag, r["hm0_m"], r["tp_s"], r["dir_deg"],
             r.get("m0_used", float("nan")) / max(true_m0, 1e-12),
             100.0*float(r.get("static", {}).get("var_in", 0.0) and
                         (r["static"]["static_var"]/max(r["static"]["var_in"], 1e-12)) or 0.0),
             r.get("static", {}).get("n_valid_cells", "-")))


def main():
    hs = 0.13
    tp = 16.0
    true_m0 = (hs/4.0)**2
    print("真值: Hs(4σ)=%.3f m ⇒ m0=%.6f ; Tp=%.1f s ; 方向=45°" % (hs, true_m0, tp))
    print("采样复现: 14 点/帧 × 600 帧 / 300 s, FOV 40×3 m, 倾斜 1.0°, 单点噪声 0.044 m")

    smp = make_cloud(hs=hs, tp=tp)
    hdr("A 现行（cell=2.0，只 m0 去静态面，网格不封顶）")
    show("A cell=2.0", run(smp, 2.0), true_m0)

    hdr("B 分格边长扫描")
    for c in (0.5, 1.0, 2.0, 4.0):
        show("B cell=%.1f" % c, run(smp, c), true_m0)

    hdr("对照：无倾斜无噪声（验证管线本身无偏）")
    show("理想 data", run(make_cloud(tilt_deg=0.0, noise=0.0), 1.0), true_m0)

    hdr("分离两种污染源：只倾斜 / 只噪声")
    show("只倾斜 1.0°", run(make_cloud(tilt_deg=1.0, noise=0.0), 1.0), true_m0)
    show("只噪声 0.044", run(make_cloud(tilt_deg=0.0, noise=0.044), 1.0), true_m0)


if __name__ == "__main__":
    main()
