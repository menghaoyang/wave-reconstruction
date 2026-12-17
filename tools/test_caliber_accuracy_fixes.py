#!/usr/bin/env python3
"""R6.15 两项精度修复的等价/真值回归测试。

覆盖：
  1. `time_series_sigma_and_sig(whiten=True)` —— SIG 静海偏高修复。
     异质探针（σ_i 不一致）下旧口径系统性偏高（σ 离散 0.5 时 +27.5%），
     新口径恒等于 4·median(σ_i)。
  2. `wave_reconstruction_method_lse_spec._remove_static_surface` +
     `estimate_lse_spectrum(static_remove_cell_m=...)` —— LSE Hm0 静海崩溃修复。
     叠一个残余倾斜（静态空间面）后旧口径 Hm0 暴涨（1° 时 +317%），
     新口径在有真值的情况下恢复到 ±8% 内，且 **Tp / dir 逐位不变**（零回归）。

用法
----
    python3 tools/test_caliber_accuracy_fixes.py
"""
import math
import os
import sys
import unittest

import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(_HERE),
                                "src", "chapter10_tutorials", "src"))

import wave_reconstruction_method_probe_grid as pg  # noqa: E402
import wave_reconstruction_method_lse_spec as lse_spec  # noqa: E402


# ───────────────────────── SIG 修复 ─────────────────────────
def _hetero_series(sigma_spread, hs=0.20, n=429, dt=0.7, seed=0, n_p=119):
    """各探针增益不同（σ_i = σ·g_i）的全高斯序列。"""
    rng = np.random.default_rng(seed)
    out = []
    t = np.arange(n) * dt
    for _ in range(n_p):
        g = float(np.exp(rng.normal(0.0, sigma_spread)))
        out.append((t, rng.normal(0.0, hs / 4.0 * g, t.size)))
    return out


class SigWhitenTests(unittest.TestCase):
    def test_whitening_is_neutral_without_spread(self):
        """所有探针 σ 相同时，白化只带来剔除每探针 1 个自由度的微小差异（<2%）。"""
        sl = _hetero_series(0.0, seed=3)
        a = pg.time_series_sigma_and_sig(sl, 60.0, 1.0 / 3.0, False, whiten=False)
        b = pg.time_series_sigma_and_sig(sl, 60.0, 1.0 / 3.0, False, whiten=True)
        self.assertAlmostEqual(a[2] / b[2], 1.0, delta=0.02)

    def test_sinusoid_matches_analytic_half_normal(self):
        """纯正弦海况下 SIG 必须复现**解析值**：
        E[top1/3|A sin φ|] / σ = 1.3506 ⇒ SIG/4σ = 1.3506/1.4991 = 0.9009。
        这说明该口径现在量的是“波形偏离高斯多少”，与探针增益配置无关。"""
        r = []
        for s in range(4):
            rng = np.random.default_rng(s)
            N, dt = 1400, 0.7
            t = np.arange(N) * dt
            sl = [(t, np.sin(2 * math.pi * t / 10.5 + rng.uniform(0, 2 * math.pi)))
                  for _ in range(40)]
            x = pg.time_series_sigma_and_sig(sl, 60.0, 1.0 / 3.0, False,
                                             whiten=True)
            r.append(x[2] / x[0])
        self.assertAlmostEqual(float(np.median(r)), 0.9009, delta=0.01)

    def test_old_formula_is_biased_by_heterogeneity(self):
        """旧口径在探针 σ 离散时必须显著偏高（这是被修复的缺陷本身）。"""
        ratios = []
        for s in range(4):
            sl = _hetero_series(0.5, seed=s)
            r = pg.time_series_sigma_and_sig(sl, 60.0, 1.0 / 3.0, False,
                                             whiten=False)
            ratios.append(r[2] / r[0])
        self.assertGreater(np.median(ratios), 1.15,
                           "旧口径应因探针异质而偏高（实测约 +27%）")

    def test_whitened_sig_independent_of_probe_heterogeneity(self):
        """白化后 SIG 必须对探针增益离散不敏感（这是修复的核心诉求）。"""
        base = None
        for spread in (0.0, 0.3, 0.5, 0.7):
            vals = []
            for s in range(3):
                sl = _hetero_series(spread, seed=s)
                r = pg.time_series_sigma_and_sig(sl, 60.0, 1.0 / 3.0, False,
                                                 whiten=True)
                vals.append(r[2] / r[0])
            med = float(np.median(vals))
            if base is None:
                base = med
            self.assertAlmostEqual(med / base, 1.0, delta=0.03,
                                   msg="spread=%.1f" % spread)

    def test_whiten_does_not_disturb_4sigma(self):
        """4σ 分支与 whiten 开关无关。"""
        sl = _hetero_series(0.4, seed=7)
        a = pg.time_series_sigma_and_sig(sl, 60.0, 1.0 / 3.0, False, whiten=False)
        b = pg.time_series_sigma_and_sig(sl, 60.0, 1.0 / 3.0, False, whiten=True)
        self.assertEqual(a[0], b[0])
        self.assertEqual(a[1], b[1])
        self.assertEqual(a[5], b[5])


# ───────────────────────── LSE 修复（R6.15/R6.16） ─────────────────────────
def _make_cloud(hs=0.20, tp=10.0, tilt_deg=0.0, noise=0.0, dur=300.0,
                n_fr=600, n_pts=14, seed=1, th_deg=45.0, fov_x=40.0, fov_y=3.0):
    """方向相干多分量随机波面点云 + 静态倾斜面 + 单点测距噪声。

    采样几何按现场复现：14 点/帧 × 600 帧 / 300 s（`_lse_points_budget` 实测算得
    14 点/帧），FOV 40 m×3 m。
    """
    rng = np.random.default_rng(seed)
    th = math.radians(th_deg)
    comps = []
    for _ in range(9):
        f = rng.normal(1.0 / tp, 0.07 / tp)
        om = 2.0 * math.pi * f
        comps.append((om, om * om / 9.81, rng.uniform(0, 2 * math.pi),
                      rng.normal()))
    T, X, Y, Z = [], [], [], []
    for i in range(n_fr):
        tt = i * dur / n_fr
        x = rng.uniform(0.0, fov_x, n_pts)
        y = rng.uniform(0.0, fov_y, n_pts)
        s = x * math.cos(th) + y * math.sin(th)
        T.append(np.full(n_pts, tt))
        X.append(x)
        Y.append(y)
        Z.append(sum(a * np.sin(om * tt - k * s + ph)
                     for om, k, ph, a in comps))
    Z = np.concatenate(Z)
    Z = Z / np.std(Z) * hs / 4.0
    X = np.concatenate(X)
    Y = np.concatenate(Y)
    T = np.concatenate(T)
    Z = Z + math.tan(math.radians(tilt_deg)) * (X - fov_x / 2.0)
    if noise > 0:
        Z = Z + rng.normal(0.0, noise, Z.size)
    return np.column_stack([T + 1.7e9, X, Y, Z])


class RemoveStaticSurfaceTests(unittest.TestCase):
    def test_removes_tilt_variance(self):
        smp = _make_cloud(tilt_deg=1.0)
        blk = lse_spec._blocks_mean(smp, 2.0)
        _, m0, info = lse_spec._remove_static_surface(
            blk[:, 0], blk[:, 1], blk[:, 2], blk[:, 3], cell_m=2.0)
        self.assertTrue(info["ok"])
        self.assertGreater(info["var_in"], 5.0 * m0)   # 静态项确实占主导
        self.assertAlmostEqual(4.0 * math.sqrt(m0), 0.20, delta=0.03)

    def test_no_tilt_is_unchanged(self):
        smp = _make_cloud(tilt_deg=0.0)
        blk = lse_spec._blocks_mean(smp, 2.0)
        _, m0, info = lse_spec._remove_static_surface(
            blk[:, 0], blk[:, 1], blk[:, 2], blk[:, 3], cell_m=2.0)
        self.assertTrue(info["ok"])
        self.assertAlmostEqual(4.0 * math.sqrt(m0), 4.0 * np.std(blk[:, 3]),
                               delta=0.02)

    def test_disabled_returns_nan(self):
        smp = _make_cloud()
        blk = lse_spec._blocks_mean(smp, 2.0)
        _, m0, info = lse_spec._remove_static_surface(
            blk[:, 0], blk[:, 1], blk[:, 2], blk[:, 3], cell_m=0.0)
        self.assertFalse(info["ok"])
        self.assertFalse(np.isfinite(m0))


class PointNoiseTests(unittest.TestCase):
    def test_recovers_known_noise_sigma(self):
        """逐帧平面残差法必须能估出注入的单点噪声（真值 0.044 m）。"""
        smp = _make_cloud(tilt_deg=1.0, noise=0.044)
        blk = lse_spec._blocks_mean(smp, 2.0)
        s2, nfr = lse_spec._estimate_point_noise(blk[:, 0], blk[:, 1],
                                                 blk[:, 2], blk[:, 3])
        self.assertGreater(nfr, 100)
        self.assertAlmostEqual(math.sqrt(s2), 0.044, delta=0.008)

    def test_zero_when_noise_free(self):
        smp = _make_cloud(tilt_deg=0.0, noise=0.0)
        blk = lse_spec._blocks_mean(smp, 2.0)
        s2, _ = lse_spec._estimate_point_noise(blk[:, 0], blk[:, 1],
                                               blk[:, 2], blk[:, 3])
        self.assertLess(math.sqrt(s2), 0.012)   # 只剩波面离平面偏差


class LseCaliberTests(unittest.TestCase):
    """Hm0 / Tp / dir 的真值回归（带现场级别的倾斜与单点噪声）。"""

    def _run(self, smp, **kw):
        lse_spec._DIR_CACHE["t"] = -1e18
        lse_spec._DIR_CACHE["dir_deg"] = None
        kw.setdefault("static_remove_cell_m", 1.0)
        kw.setdefault("nf_max", 60)
        return lse_spec.estimate_lse_spectrum(
            smp, window_sec=300.0, dir_cache_enable=False, **kw)

    def test_hm0_immune_to_static_tilt(self):
        for tilt in (0.0, 0.5, 1.0):
            smp = _make_cloud(tilt_deg=tilt)
            old = self._run(smp, static_remove_cell_m=0.0, nf_max=0)
            new = self._run(smp)
            self.assertEqual(new.get("fail", "ok"), "ok")
            self.assertAlmostEqual(new["hm0_m"], 0.20, delta=0.03,
                                   msg="tilt=%.1f" % tilt)
        # 旧口径在 1° 倾斜时确实严重偏高（缺陷本体）
        self.assertGreater(
            self._run(_make_cloud(tilt_deg=1.0), static_remove_cell_m=0.0,
                      nf_max=0)["hm0_m"], 0.5)

    def test_hm0_is_sampling_limited_by_point_noise(self):
        """**已知局限**：14 单点/帧时静海下 LSE Hm0 偏高约 1/3，且不可用"估计-扣除"修复。

        实测（真值 Hm0=0.20）：
          无噪声        → 0.195（−2.3%），noise_ratio≈0.19
          单点噪声 0.044 → 0.266（+33%），noise_ratio≈0.40
        扣掉逐帧平面残差方差会过扣到 −31%（现场），因为那里面还含真实亚平面波面；
        自相关外推也失效（每格相邻样本间隔 ≈4.3 s ≈ T/4，R(1..3) 已在振荡区）。
        ⇒ 只能靠提高 `lse_max_rows_total`（每帧点数）解决。这里锁定现状并把
        `noise_ratio` 作为可监控诊断。

        ⚠ R6.23 起噪声估法由「逐帧平面拟合残差」改为「帧内最近邻差分」
        （`_estimate_point_noise_nn`），因为前者在 40 m×3 m 视场里把真实亚平面
        波面也算进残差、高估 1.9~7.7 倍，导致扣除时过扣（现场 LSE/4σ=−15.3%）。
        新估法在**无噪声**合成波面上仍会报出 ≈21 mm 的"表观噪声"——这不是噪声，
        而是波面自身的空间梯度（最近邻差分无法区分二者）。
        因此这里：
          · 不再断言 clean 的 noise_ratio 绝对上界（旧的 <0.02 是按平面法标的）；
          · 改为断言**有噪声时应显著高于无噪声**——这才是该诊断量的判别力所在；
          · 同时锁定 Hm0 的绝对表现（无噪声准、加噪声偏高）。
        """
        clean = self._run(_make_cloud(tilt_deg=1.0, noise=0.0))
        noisy = self._run(_make_cloud(tilt_deg=1.0, noise=0.044))
        self.assertAlmostEqual(clean["hm0_m"], 0.20, delta=0.03)
        # R6.23 新估法：无噪声时残留的是波面空间梯度，量级 ~0.2；有噪声时应更高
        self.assertLess(clean["static"]["noise_ratio"], 0.30)
        self.assertGreater(noisy["hm0_m"], 0.24)
        self.assertLess(noisy["hm0_m"], 0.32)
        self.assertGreater(noisy["static"]["noise_ratio"], 0.25)
        self.assertGreater(noisy["static"]["noise_ratio"],
                           clean["static"]["noise_ratio"] * 1.3,
                           "加噪声后 noise_ratio 未显著高于无噪声基线")
        # ── 两种噪声估法在**合成数据**上的表现（重要记录）──
        # 合成云是「单方向平面波 + 无噪声」，此时：
        #   · 平面拟合法  → ~1.7 mm（正确：平面波在 40×3 m 内本就接近平面）
        #   · 近邻差分法  → ~21 mm（高估：14 点随机撒点，最近邻间距可达数米，
        #                          差分里的主项是**波面沿该间距的高度差**）
        # 而在**真实数据**上正好相反（多向波 + 真实噪声）：
        #   · 平面拟合法  → 高估 1.9~7.7 倍（把亚平面波面算成残差）⇒ 扣除时过扣
        #   · 近邻差分法  → 0.89~0.93 倍（更准）
        # ⇒ 结论：**合成数据无法判定两种估法的优劣**，只能验证它们各自的机制。
        #    `noise_ratio` 的绝对值必须结合 `noise_est_method` 一起解读。
        self.assertIn("noise_sigma_plane_m", clean["static"])
        self.assertLess(clean["static"]["noise_sigma_plane_m"], 0.005,
                        "无噪声合成数据上平面拟合法应当接近 0")
        self.assertGreater(clean["static"]["noise_sigma_m"],
                           clean["static"]["noise_sigma_plane_m"],
                           "合成数据上近邻差分法会高估（波面梯度混入）")

    def test_tp_recovers_under_tilt(self):
        """1° 倾斜下 Tp 必须回到真值 ±15%（修复前 16 s 报成 2.7 s）。"""
        for tp in (10.0, 16.0):
            r = self._run(_make_cloud(tp=tp, tilt_deg=1.0, noise=0.044))
            self.assertAlmostEqual(r["tp_s"], tp, delta=0.15 * tp,
                                   msg="tp=%.1f" % tp)

    def test_nf_cap_prevents_degeneracy(self):
        """无噪无倾斜的理想数据：不封顶时拟合能量相对真值爆掉（病态），封顶后恢复。

        判据用 `m0_spec / m0_used`（拟合谱能量 / 真能量）——它是病态的直接指纹：
        实测 Tp=16 s 时 nf 不封顶给 24.6 倍（谱被摊平、argmax 落到带边 3.87 s），
        nf=60 给 0.93 倍。
        """
        smp = _make_cloud(tp=16.0, tilt_deg=0.0, noise=0.0)
        bad = self._run(smp, nf_max=0)
        good = self._run(smp, nf_max=60)
        bad_ratio = bad["m0_spec"] / max(bad["m0_used"], 1e-15)
        good_ratio = good["m0_spec"] / max(good["m0_used"], 1e-15)
        self.assertGreater(bad_ratio, 5.0, "未封顶时应出现拟合能量爆掉")
        self.assertGreater(good_ratio, 0.3)
        self.assertLess(good_ratio, 3.0)
        self.assertAlmostEqual(good["tp_s"], 16.0, delta=0.25 * 16.0)

    def test_tp_edge_gate_blocks_band_edge_peak(self):
        """R6.19：谱峰贴在带边时不发布 Tp（两种边都要拦），带内不动。"""
        f = np.linspace(0.03, 0.5, 8)
        df = float(f[1] - f[0])
        mask = np.ones(8, dtype=bool)
        # 低频边、高频边都应判为贴边；中间 bin 不应
        for pos, want in ((0, True), (1, True), (3, False), (6, True), (7, True)):
            e = np.zeros(8)
            e[pos] = 1.0
            tp, at_edge = lse_spec._parab_tp(f, e, mask, df, 2)
            self.assertEqual(at_edge, want, "bin=%d" % pos)
            self.assertAlmostEqual(tp, 1.0 / f[pos], places=9)

    def test_edge_gate_sets_nan_and_keeps_raw(self):
        """贴边时 tp/tp_i 置 NaN 并给出方向；关闭门控则原值保留。"""
        for ipk, want in ((0, "low"), (1, "low"), (2, ""),
                         (57, ""), (58, "high"), (59, "high")):
            tp, tpi, edge = lse_spec._gate_tp(12.3, 12.1, ipk, 60, 2, True)
            self.assertEqual(edge, want, "ipk=%d" % ipk)
            if want:
                self.assertFalse(np.isfinite(tp))
                self.assertFalse(np.isfinite(tpi))
            else:
                self.assertAlmostEqual(tp, 12.3)
                self.assertAlmostEqual(tpi, 12.1)
        # 关闭门控：一律原样返回，但应仍报告自身是第几个 bin（由调用方决定）
        tp, tpi, edge = lse_spec._gate_tp(12.3, 12.1, 0, 60, 2, False)
        self.assertEqual(edge, "")
        self.assertAlmostEqual(tp, 12.3)
        self.assertAlmostEqual(tpi, 12.1)

    def test_diagnostics_present(self):
        r = self._run(_make_cloud(noise=0.044))
        for key in ("static", "var_obs", "m0_used", "m0_spec"):
            self.assertIn(key, r)
        self.assertTrue(r["static"]["ok"])
        self.assertIn("noise_sigma_m", r["static"])


class RowsBudgetAndGridTests(unittest.TestCase):
    """R6.20：方向层限行（dir_max_rows）与方向层线性频点网格。

    背景：`_blocks_mean` **保留整帧**（同帧各点共享时间戳、不跨帧平均），所以
    方向层行数 = 帧数 × 每帧点数，会随 `lse_max_rows_total` 线性膨胀。而方向层
    的未知量只有 2×48=96 个，`_design` 的 lstsq 又是 O(N·p²) ⇒ 实测 474 点/帧
    下方向层吃掉单次 LSE 的 99.4%（123.49 s vs 限行后 4.92 s）。
    """

    def _run(self, smp, **kw):
        lse_spec._DIR_CACHE["t"] = -1e18
        lse_spec._DIR_CACHE["dir_deg"] = None
        kw.setdefault("static_remove_cell_m", 1.0)
        kw.setdefault("nf_max", 60)
        return lse_spec.estimate_lse_spectrum(
            smp, window_sec=300.0, dir_cache_enable=False, **kw)

    def test_dir_rows_used_reported_and_capped(self):
        """`dir_rows_used` 必须报告实际进方向层的行数，且被 dir_max_rows 截断。

        同时锁定「限行不可用于静海」这一结论：本夹具是 Hs=0.2 + 1° 静态倾斜
        （现场实测 x 向残余斜率 3.77°，与之同量级），θ 的 RSS 面近乎平坦，
        子采样会让 θ 乱跳（实测 47.8° → 175.5°），而 **Hm0/Tp 不受影响**。
        """
        smp = _make_cloud(tilt_deg=1.0, noise=0.044, n_pts=120)
        full = self._run(smp, dir_max_rows=0)
        capped = self._run(smp, dir_max_rows=500)
        self.assertGreater(full["dir_rows_used"], 500)
        self.assertEqual(capped["dir_rows_used"], 500)
        # 两个都要出结果、Tp/Hm0 一致；只有 θ 不可依赖
        self.assertEqual(full.get("fail", "ok"), "ok")
        self.assertEqual(capped.get("fail", "ok"), "ok")
        self.assertAlmostEqual(capped["hm0_m"], full["hm0_m"], delta=0.02)
        self.assertAlmostEqual(capped["tp_s"], full["tp_s"], delta=0.3)

    def test_dir_row_cap_noop_when_below_cap(self):
        """行数 ≤ 上限时必须走原路径：结果与关闭限行**逐位相同**。"""
        smp = _make_cloud(tilt_deg=1.0, noise=0.044, n_pts=14)
        off = self._run(smp, dir_max_rows=0)
        on = self._run(smp, dir_max_rows=10 ** 7)
        self.assertEqual(off["dir_rows_used"], on["dir_rows_used"])
        for key in ("dir_deg", "hm0_m", "tp_s", "tm01_s", "rss_norm"):
            self.assertEqual(off[key], on[key], msg=key)

    def test_dir_grid_is_log_spaced(self):
        """方向层频点必须是**对数**网格（R6.20 试过线性，已回退）。

        geomspace(0.03,0.50,48) 最低段 Δf=0.00188 Hz，只有 90 s 时窗瑞利分辨率
        1/90=0.0111 Hz 的 0.17 倍 ⇒ 设计矩阵 cond≈2.25e14、有效秩 84/96。
        换 linspace 后 cond=4.36、满秩 96/96，5 个真实方向 bag 上方向/Hm0/Tp
        完全不变；但拟合变“诚实”后 rss_norm 从 ~0 抬到 0.34~0.41（静海合成），
        逼近 rss_invalid=0.6，而现场实测 x 向残余斜率 3.77° 会让它直接超限、
        整路 LSE 返回 NaN。故保留对数网格，这就是**当前计划行为**的锁。
        """
        import wave_reconstruction_method_dir_lse as dir_lse
        seen = []
        orig = dir_lse._design

        def spy(t, x, y, z, theta_rad, omegas, ks):
            if not seen:
                seen.append(np.array(omegas, dtype=float))
            return orig(t, x, y, z, theta_rad, omegas, ks)

        dir_lse._design = spy
        try:
            self._run(_make_cloud(tilt_deg=1.0, noise=0.0, n_pts=14))
        finally:
            dir_lse._design = orig
        self.assertTrue(seen, "方向层没有调用 _design")
        om = seen[0]
        self.assertGreater(om.size, 8)
        # 对数网格：相邻间隔之**比**恒定（线性网格该比值恒为 1）
        d = np.diff(om)
        ratio = d[1:] / d[:-1]
        self.assertLess(float(np.max(np.abs(ratio - float(np.mean(ratio))))),

                        1e-9, "相邻间隔比不恒定 ⇒ 不是对数网格")
        self.assertGreater(float(np.max(d) / np.min(d)), 5.0)
        self.assertAlmostEqual(float(om[0]), 2.0 * math.pi * 0.03, places=9)
        self.assertAlmostEqual(float(om[-1]), 2.0 * math.pi * 0.50, places=9)

    def test_build_basis_chunked_matches_dense(self):
        """`_build_basis` 分块版必须与整体版一致（分块只为降内存）。"""
        rng = np.random.default_rng(7)
        n, J = 5000, 12
        t = np.sort(rng.uniform(0.0, 300.0, n))
        u = rng.uniform(0.0, 40.0, n)
        z = rng.normal(0.0, 0.3, n)
        w = rng.uniform(0.2, 1.0, n)
        om = 2.0 * math.pi * np.linspace(0.03, 0.50, J)
        ks = om * om / 9.81
        dense = lse_spec._build_basis(t, u, z, om, ks, w, chunk_rows=0)
        for chunk in (1, 997, 2500):
            blk = lse_spec._build_basis(t, u, z, om, ks, w, chunk_rows=chunk)
            for a, b in zip(dense, blk):
                np.testing.assert_allclose(a, b, rtol=1e-11, atol=1e-11,
                                           err_msg="chunk=%d" % chunk)

    def test_scan_threads_bitwise_identical(self):
        """R6.21：`scan_threads=1/2/4` 必须给出**逐位相同**的结果。

        σ_θ 自举原本是纯串行的 `[rss_k(thh) for thh in thetas]`，占 79 点/帧档
        单次估计的 66%（实测 13.73 s 中 9.1 s），把整体并行加速比从 1.55× 拖到
        1.16×。改成池化后每个角度仍独立求值，只是分块执行 ⇒ 结果不变。
        """
        smp = _make_cloud(tilt_deg=0.5, noise=0.022, n_pts=40)
        ref = self._run(smp, scan_threads=1)
        self.assertEqual(ref.get("fail", "ok"), "ok")
        for thr in (2, 4):
            got = self._run(smp, scan_threads=thr)
            for key in ("dir_deg", "sigma_deg", "hm0_m", "tp_s", "tm01_s",
                        "rss_norm"):
                self.assertEqual(ref[key], got[key],
                                 msg="%s @threads=%d" % (key, thr))

    def test_refine_angle_matches_golden(self):
        """R6.22：并行细网格细化必须与串行黄金分割给出同一方向。

        原 `_golden` 在全量行上串行跑 ~13 次 lstsq（实测 4.05 s 中的 1.8 s）。
        改为 ±1.5°/step 0.30°（11 点）并行 + 抛物线插值后实测 1.43× 加速，
        dir 45.04→45.03（Δ0.01°）、Hm0/Tp 完全不变。
        """
        rss = lambda th: (th - 47.3) ** 2 + 0.5
        g_th, g_rss = lse_spec._refine_angle(rss, 46.0, 6.0, 0.1, 0.0, 0.30, None)
        f_th, f_rss = lse_spec._refine_angle(
            rss, 46.0, 6.0, 0.1, 1.5, 0.30,
            lambda fn, g: np.array([fn(t) for t in g], dtype=float))
        self.assertAlmostEqual(f_th, 47.3, delta=0.05)
        self.assertAlmostEqual(g_th, 47.3, delta=0.05)
        self.assertLess(abs(f_th - g_th), 0.05)
        # RSS 只要求同量级：细网格用的是抛物线**顶点估计**，而 golden 是实测
        # 点上的取值，两者不必逐位相同。
        self.assertAlmostEqual(f_rss, g_rss, delta=0.02)

    def test_refine_angle_falls_back_at_edge(self):
        """细网格最低点落在端点时必须回退（真极值可能在窗口外）。"""
        # 极值在 47.3，但窗口只给到 46±1.5 ⇒ 最低点必在右端点
        rss = lambda th: (th - 47.3) ** 2 + 0.5
        th, _ = lse_spec._refine_angle(
            rss, 46.0, 6.0, 0.1, 1.5, 0.30,
            lambda fn, g: np.array([fn(t) for t in g], dtype=float))
        # 回退到 golden 后应仍能找到 47.3（范围 ±9°）
        self.assertAlmostEqual(th, 47.3, delta=0.1)

    def test_sigma_cache_reuses_within_interval(self):
        """R6.22：σ_θ 在 `sigma_min_interval_sec` 内复用上轮值。"""
        smp = _make_cloud(tilt_deg=0.5, noise=0.022, n_pts=40)
        lse_spec._SIGMA_CACHE["t"] = -1e18
        lse_spec._SIGMA_CACHE["sigma"] = None
        first = self._run(smp, sigma_enable=True, sigma_min_interval_sec=600.0)
        self.assertEqual(first.get("fail", "ok"), "ok")
        self.assertFalse(first["sigma_reused"])
        self.assertTrue(np.isfinite(first["sigma_deg"]))
        second = self._run(smp, sigma_enable=True, sigma_min_interval_sec=600.0)
        self.assertTrue(second["sigma_reused"])
        self.assertEqual(second["sigma_deg"], first["sigma_deg"])
        # 间隔设为 0 时不复用
        lse_spec._SIGMA_CACHE["t"] = -1e18
        lse_spec._SIGMA_CACHE["sigma"] = None
        off = self._run(smp, sigma_enable=True, sigma_min_interval_sec=0.0)
        self.assertFalse(off["sigma_reused"])

    def test_more_points_improve_hm0(self):
        """锁定 R6.20 的主要发现：**波远大于单点噪声**时，提高点/帧改善 Hm0。

        真实 bag（Hs=2.0 m，σ_wave=0.43 m vs σ_n=0.042 m）实测：
          14 点/帧（rows_total=9000）→ Hm0 1.733（−13.4%）
          100 点/帧                    → 1.917（−4.2%）
          474 点/帧（rows_total=300000）→ 1.976（−1.2%）
        而 Tp、浪向三档完全相同（7.07 s / 45.0°）——受益的只有 Hm0。

        ⚠ 静海（Hs=0.2 m）不适用：那里 Hm0 的 +31% 是**单点测距噪声**贡献，
        加行只降低方差估计的统计抖动、不降低偏差本身（见
        `test_hm0_is_sampling_limited_by_point_noise`）。
        这里显式关闭方向层限行，只测行数对 Hm0 的影响。
        """
        kw = dict(hs=2.0, tp=10.0, tilt_deg=1.0, noise=0.044)
        few = self._run(_make_cloud(n_pts=14, **kw), dir_max_rows=0)
        many = self._run(_make_cloud(n_pts=200, **kw), dir_max_rows=0)
        self.assertEqual(few.get("fail", "ok"), "ok")
        self.assertEqual(many.get("fail", "ok"), "ok")
        err_few = abs(few["hm0_m"] / 2.0 - 1.0)
        err_many = abs(many["hm0_m"] / 2.0 - 1.0)
        self.assertLess(err_many, err_few,
                        "点数增加后 Hm0 误差未改善：%.3f%% → %.3f%%"
                        % (100 * err_few, 100 * err_many))
        # Tp 与方向不受点数影响
        self.assertAlmostEqual(few["tp_s"], 10.0, delta=1.5)
        self.assertAlmostEqual(many["tp_s"], 10.0, delta=1.5)
        self.assertAlmostEqual(few["dir_deg"], 45.0, delta=4.0)
        self.assertAlmostEqual(many["dir_deg"], 45.0, delta=4.0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
