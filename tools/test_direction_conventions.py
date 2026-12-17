#!/usr/bin/env python3
"""三个浪向口径的「约定核对」——用同一合成波场测每个口径实际输出什么。

三个口径的数学约定（从源码读出）
--------------------------------
1. **LSE 谱峰向** `lse_dir_deg`（`wave_reconstruction_method_lse_spec.py`）
   模型 `z ≈ Σ[a cos(ωt − k s) + b sin(ωt − k s)]`，`s = x cosθ + y sinθ`。
   即 θ 是**传播方向** u=(cosθ, sinθ) 与 +x 轴的夹角；返回前做了 `th_hat %= 180`
   ⇒ **模 180°**（长峰波的正反传播在单一频率基下不可分）。

2. **梯度结构张量向** `grad_dir_deg`（`wave_reconstruction.py::_update_grad_dir`）
   逐点邻域平面拟合得 ∇η，累加 `Sxx=Σgx², Sxy=Σgxgy, Syy=Σgy²`；
   取**最大特征值**方向 = ∇η 方向。对 `η = A cos(ωt − k·u·r)` 有
   `∇η = −A k u sin(...)` ⇒ ∇η ∥ u ⇒ 同样给出**传播方向**，再 `% 180`
   ⇒ **模 180°**。

3. **探针阵向** `probe_dir_deg`（`wave_reconstruction_method_zc.py::
   _estimate_probe_array_direction`）
   十字基线互相关时滞 `τ = 下游滞后`；中心为 a、东/北探针为 b，则
   `τ_x/Δx = u_x/c_p`、`τ_y/Δy = u_y/c_p`，相速度消去后
   `θ = atan2(u_y, u_x)` ⇒ **传播方向，未取模**，范围 (−180°, 180°]。

因此三者应满足：`mod180(probe) ≈ LSE ≈ grad ≈ θ_true (mod 180)`。
本脚本用已知 θ_true 的合成波场逐项实测，把偏差量化出来。

用法：python3 tools/test_direction_conventions.py
"""
import math
import os
import sys
import unittest

import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(_HERE),
                                "src", "chapter10_tutorials", "src"))

import wave_reconstruction_method_lse_spec as lse_spec  # noqa: E402
import wave_reconstruction_method_zc as zc  # noqa: E402
from wave_reconstruction_method_fft import (  # noqa: E402
    _gradient_structure_tensor_raw,
)

G = 9.81
TP = 14.0


def _comps(seed=0, tp=TP, n=9, spread=0.05):
    rng = np.random.default_rng(seed)
    out = []
    for _ in range(n):
        f = rng.normal(1.0 / tp, spread / tp)
        om = 2.0 * math.pi * f
        out.append((om, om * om / G, rng.uniform(0, 2 * math.pi), rng.normal()))
    return out


def _eta(comps, t, x, y, th_deg):
    th = math.radians(th_deg)
    s = x * math.cos(th) + y * math.sin(th)
    return sum(a * np.sin(om * t - k * s + ph) for om, k, ph, a in comps)


def make_cloud(th_deg, dur=300.0, n_fr=600, n_pts=14, seed=1,
               fov_x=40.0, fov_y=3.0, hs=0.3, tilt_deg=1.0, noise=0.044):
    comps = _comps(seed)
    rng = np.random.default_rng(seed)
    T, X, Y, Z = [], [], [], []
    for i in range(n_fr):
        tt = i * dur / n_fr
        x = rng.uniform(0.0, fov_x, n_pts)
        y = rng.uniform(0.0, fov_y, n_pts)
        T.append(np.full(n_pts, tt))
        X.append(x)
        Y.append(y)
        Z.append(_eta(comps, tt, x, y, th_deg))
    Z = np.concatenate(Z)
    Z = Z / np.std(Z) * hs / 4.0
    X = np.concatenate(X)
    Y = np.concatenate(Y)
    T = np.concatenate(T)
    Z = Z + math.tan(math.radians(tilt_deg)) * (X - fov_x / 2.0)
    if noise > 0:
        Z = Z + rng.normal(0.0, noise, Z.size)
    return np.column_stack([T + 1.7e9, X, Y, Z]), comps


_CLOUD_KEYS = ("dur", "n_fr", "n_pts", "seed", "fov_x", "fov_y", "hs",
               "tilt_deg", "noise")


def dir_lse(th_deg, **kw):
    cloud_kw = {k: v for k, v in kw.items() if k in _CLOUD_KEYS}
    est_kw = {k: v for k, v in kw.items() if k not in _CLOUD_KEYS}
    smp, _ = make_cloud(th_deg, **cloud_kw)
    lse_spec._DIR_CACHE["t"] = -1e18
    lse_spec._DIR_CACHE["dir_deg"] = None
    est_kw.setdefault("static_remove_cell_m", 1.0)
    est_kw.setdefault("nf_max", 60)
    r = lse_spec.estimate_lse_spectrum(smp, window_sec=300.0,
                                       dir_cache_enable=False, **est_kw)
    return r["dir_deg"]


def dir_grad(th_deg, n_pts=1500, win_sec=300.0, **kw):
    """复现 `_update_grad_dir` 的累加 + 特征向量取角。

    必须用**现场密度**的点云（约 1.5 万点/帧，实测参与 485 点）：梯度法靠
    1.5 m 邻域平面拟合，LSE 那种 14 点/帧的稀疏采样根本没有邻居，会给出
    与真值无关的常数角。
    """
    smp, _ = make_cloud(th_deg, n_fr=40, n_pts=n_pts, **kw)
    hist = []
    for stamp in np.unique(smp[:, 0])[::4]:
        blk = smp[smp[:, 0] == stamp]
        r = _gradient_structure_tensor_raw(blk[:, 1], blk[:, 2], blk[:, 3],
                                           radius=1.5, min_nb=1)
        if r is not None:
            hist.append(r)
    if len(hist) < 5:
        return float("nan")
    sxx = sum(h[0] for h in hist)
    sxy = sum(h[1] for h in hist)
    syy = sum(h[2] for h in hist)
    tr = sxx + syy
    det = sxx * syy - sxy * sxy
    disc = max(0.0, tr * tr / 4.0 - det)
    lam = tr / 2.0 + math.sqrt(disc)
    if abs(sxy) > 1e-12:
        vx, vy = lam - syy, sxy
    else:
        vx, vy = (1.0, 0.0) if sxx >= syy else (0.0, 1.0)
    return math.degrees(math.atan2(vy, vx)) % 180.0


def dir_probe(th_deg, tp=TP):
    """复现 `_estimate_probe_array_direction` 的输入（十字探针阵时间序列）。"""
    comps = _comps(1)
    spacing = 4.0
    centers = []
    series = []
    t = np.arange(0.0, 300.0, 0.5)
    for j in range(3):
        for i in range(3):
            cx, cy = i * spacing, j * spacing
            centers.append((cx, cy))
            s = cx * math.cos(math.radians(th_deg)) + cy * math.sin(math.radians(th_deg))
            z = np.array([_eta(comps, tt, s, 0.0, 0.0) for tt in t])
            series.append((t.copy(), z))
    r = zc._estimate_probe_array_direction(series, np.asarray(centers),
                                          tp, min_span_sec=90.0, min_corr=0.15)
    return r[0] if r is not None else float("nan")


def _d180(a, b):
    return abs((a - b + 90.0) % 180.0 - 90.0)


class DirectionConventionTests(unittest.TestCase):
    def test_all_three_recover_truth_mod180(self):
        """**约定**校验：在无残余倾斜、无噪声的理想波场上，三个口径都必须复原真值。

        这是“约定”层面的断言——它把每个口径的参考轴、符号与模数钉死。
        现场实测的偏差来自 1° 残余倾斜（见 test_tilt_sensitivity），不是约定不同。
        """
        for th in (20.0, 55.0, 110.0, 150.0):
            dl = dir_lse(th, tilt_deg=0.0, noise=0.0)
            dg = dir_grad(th, tilt_deg=0.0, noise=0.0)
            dp = dir_probe(th) % 180.0
            self.assertLess(_d180(dl, th), 10.0, "LSE th=%.0f got %.1f" % (th, dl))
            self.assertLess(_d180(dg, th), 10.0, "grad th=%.0f got %.1f" % (th, dg))
            self.assertLess(_d180(dp, th), 15.0, "probe th=%.0f got %.1f" % (th, dp))

    def test_tilt_sensitivity_documented(self):
        """记录已知局限：1° 残余倾斜会把 LSE / 梯度法方向打坏，而探针阵向免疫。

        探针阵向基于**时间**互相关时滞，逐探针的均值/静态面在时滞估计中天然
        抵消，所以它是对照基准。这也说明方向口径的正解是修**安装角标定**，
        而不是在算法里补静态面。
        """
        th = 55.0
        self.assertLess(_d180(dir_lse(th, tilt_deg=0.0, noise=0.0), th), 10.0)
        self.assertGreater(_d180(dir_lse(th, tilt_deg=1.0, noise=0.0), th), 15.0)
        # 探针阵向不受倾斜影响（它只用时间互相关时滞，逐探针静态面天然抵消）
        self.assertLess(_d180(dir_probe(th) % 180.0, th), 15.0)

    def test_output_ranges_match_documented_periods(self):
        """纯约定断言（R6.34 更新）：

        · `dir_lse` 已放开到 **0~360°**（深水色散 k=ω²/g 非线性，RSS 面本身
          可分辨 180°），所以它**可以**落在 [180,360)；
        · `dir_grad` 仍是 **0~180°**（结构张量对波面取反不变，真二义）；
        · `dir_probe` 是 atan2 直出，取模后覆盖 360°。
        """
        for th in (20.0, 55.0, 110.0, 150.0, 200.0, 300.0):
            v_lse = dir_lse(th) % 360.0
            self.assertGreaterEqual(v_lse, 0.0)
            self.assertLess(v_lse, 360.0)
            v_grd = dir_grad(th)
            self.assertGreaterEqual(v_grd, 0.0)
            self.assertLess(v_grd, 180.0, "grad 必须仍是 mod180")
        # LSE 应能给出 180~360 的解（否则等于没放开）
        high = [dir_lse(th) % 360.0 for th in (200.0, 300.0)]
        self.assertTrue(any(v > 180.0 for v in high),
                        "dir_lse 未能给出 >180° 的解：%s" % high)
        # 探针阵向是 atan2 直出（可能为负），取模后覆盖 360°
        vals = [dir_probe(th) % 360.0 for th in (20.0, 55.0, 110.0, 150.0)]
        for v in vals:
            self.assertGreaterEqual(v, 0.0)
            self.assertLess(v, 360.0)

    def test_probe_is_full_circle(self):
        """探针阵向未取模：反向波应差 180°。"""
        a = dir_probe(35.0)
        b = dir_probe(215.0)
        self.assertGreater(abs(abs(((a - b + 180.0) % 360.0) - 180.0)), 150.0)

    def test_tilt_sensitivity_documented(self):
        """记录已知局限：1° 残余倾斜会毁掉梯度法方向，而探针阵向完全免疫。

          θ_true   LSE    梯度   探针        （叠 1° 倾斜 + 0.044 m 噪声）
           20     48.7    1.6   20.0
           55     51.1    2.8   55.0
          110    130.2    3.3  110.0
          150    133.6    2.1  150.1

        结论：方向口径的正解是修**安装角标定**（残余倾斜本身），不是在算法里
        补静态面 —— 细长视场（40 m × 3 m）下静态 x 倾斜与波面 x 梯度不可分。
        """
        th = 55.0
        # 梯度法被倾斜完全钉死在 ~0°（真值 55°，误差 > 40°）
        self.assertGreater(_d180(dir_grad(th), th), 40.0)
        # 探针阵向不受影响
        self.assertLess(_d180(dir_probe(th) % 180.0, th), 5.0)
        # LSE 在低角（20°）被带偏 ~29°
        self.assertGreater(_d180(dir_lse(20.0), 20.0), 15.0)


if __name__ == "__main__":
    print("≡ 约定实测（θ_true 与各口径输出，单位度）")
    print("理想波场（无残余倾斜/无噪声）—— 验证“约定”")
    print("%8s %10s %10s %12s %12s" % ("θ_true", "LSE", "梯度", "探针", "mod180(探针)"))
    for th in (20.0, 55.0, 110.0, 150.0):
        dl = dir_lse(th, tilt_deg=0.0, noise=0.0)
        dg = dir_grad(th, tilt_deg=0.0, noise=0.0)
        dp = dir_probe(th)
        print("%8.1f %10.1f %10.1f %12.1f %12.1f"
              % (th, dl, dg, dp, dp % 180.0))
    print("\n现场条件（叠 1° 残余倾斜 + 0.044 m 单点噪声）—— 验证“精度”")
    print("%8s %10s %10s %12s %12s" % ("θ_true", "LSE", "梯度", "探针", "mod180(探针)"))
    for th in (20.0, 55.0, 110.0, 150.0):
        dl = dir_lse(th)
        dg = dir_grad(th)
        dp = dir_probe(th)
        print("%8.1f %10.1f %10.1f %12.1f %12.1f"
              % (th, dl, dg, dp, dp % 180.0))
    print()
    unittest.main(verbosity=2)
