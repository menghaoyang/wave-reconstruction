#!/usr/bin/env python3
"""R6.14 口径合并的等价性回归测试。

覆盖两处合并：
  1. `time_series_sigma_and_sig` —— 一次遍历同时给 4σ 与 SIG，
     必须与 `time_series_sigma` / `time_series_sig` 各自的结果**完全一致**。
  2. `_spectral_hm0_and_period` —— 一次 rfft 同时给 Hm0 与谱峰周期，
     必须与 `_spectral_hm0` / `_spectral_peak_period` 各自的结果一致。

以及 `_as_tz_arrays` 对两种输入格式的处理。

用法
----
    python3 tools/test_caliber_merge.py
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
import wave_reconstruction_method_zc as zc  # noqa: E402


def _synth_probe(t0, n, dt, amp, period, phase, noise=0.0, seed=0):
    rng = np.random.default_rng(seed)
    t = t0 + np.arange(n, dtype=float) * dt
    z = amp * np.sin(2.0 * math.pi * t / period + phase)
    if noise > 0.0:
        z = z + rng.normal(0.0, noise, size=n)
    return t, z


def _as_tuples(t, z):
    return list(zip(t.tolist(), z.tolist()))


class TzArrayTests(unittest.TestCase):
    def test_accepts_tuple_list(self):
        t, z = _synth_probe(0.0, 200, 0.7, 0.5, 8.0, 0.3)
        ta, za = pg._as_tz_arrays(_as_tuples(t, z))
        np.testing.assert_allclose(ta, t, rtol=0, atol=0)
        np.testing.assert_allclose(za, z, rtol=0, atol=0)

    def test_accepts_prebuilt_arrays(self):
        t, z = _synth_probe(0.0, 200, 0.7, 0.5, 8.0, 0.3)
        ta, za = pg._as_tz_arrays((t, z))
        self.assertIs(ta, t)
        self.assertIs(za, z)

    def test_none_and_garbage(self):
        self.assertIsNone(pg._as_tz_arrays(None))
        self.assertIsNone(pg._as_tz_arrays([("a", "b")]))


class SigmaAndSigEquivalenceTests(unittest.TestCase):
    """合并实现必须与两个原实现逐位一致。"""

    def _series(self, n_probes=7, n=420, dt=0.7):
        out = []
        for i in range(n_probes):
            out.append(_as_tuples(*_synth_probe(
                t0=float(i) * 0.13, n=n, dt=dt, amp=0.4 + 0.05 * i,
                period=8.0 + 0.4 * i, phase=0.2 * i, noise=0.05, seed=i)))
        return out

    def test_matches_individual_implementations(self):
        series = self._series()
        combined = pg.time_series_sigma_and_sig(series, 60.0, 1.0 / 3.0, False,
                                               whiten=False)
        self.assertIsNotNone(combined)
        hs4_c, sig_med_c, hs_td_c, a_sig_c, sig_pool_c, n_pr_c, span_c, n_samp_c = combined

        ref_sigma = pg.time_series_sigma(series, 60.0, False)
        ref_sig = pg.time_series_sig(series, 60.0, 1.0 / 3.0, False)
        self.assertIsNotNone(ref_sigma)
        self.assertIsNotNone(ref_sig)

        self.assertAlmostEqual(hs4_c, ref_sigma[0], places=12)
        self.assertAlmostEqual(sig_med_c, ref_sigma[1], places=12)
        self.assertEqual(n_pr_c, ref_sigma[2])

        self.assertAlmostEqual(hs_td_c, ref_sig[0], places=12)
        self.assertAlmostEqual(a_sig_c, ref_sig[1], places=12)
        self.assertAlmostEqual(sig_pool_c, ref_sig[2], places=12)
        self.assertEqual(n_pr_c, ref_sig[3])
        self.assertAlmostEqual(span_c, ref_sig[4], places=9)
        self.assertEqual(n_samp_c, ref_sig[5])

    def test_accepts_prebuilt_arrays_identically(self):
        series = self._series()
        arrays = [pg._as_tz_arrays(s) for s in series]
        a = pg.time_series_sigma_and_sig(series, 60.0, 1.0 / 3.0, False)
        b = pg.time_series_sigma_and_sig(arrays, 60.0, 1.0 / 3.0, False)
        for x, y in zip(a, b):
            self.assertAlmostEqual(float(x), float(y), places=12)

    def test_returns_none_when_no_valid_probe(self):
        series = [_as_tuples(*_synth_probe(0.0, 400, 0.7, 0.4, 8.0, 0.1))[:1]
                  for _ in range(3)]  # 每个只有 1 个样本
        self.assertIsNone(pg.time_series_sigma_and_sig(series, 60.0))


class PrebuiltArrayReuseTests(unittest.TestCase):
    """预转换数组路径必须与元组路径逐位一致（R6.14 的全部复用点）。"""

    def _series(self, n_probes=6, n=320, dt=0.7, seed0=100):
        out = []
        for i in range(n_probes):
            out.append(_synth_probe(0.0, n, dt, 0.35 + 0.03 * i, 7.0 + 0.5 * i,
                                    0.4 * i, noise=0.03, seed=seed0 + i))
        return out

    def test_probe_spectrum(self):
        pairs = self._series()
        tuples = [_as_tuples(t, z) for t, z in pairs]
        a = pg._probe_spectrum(pairs, 2.5, 20.0)
        b = pg._probe_spectrum(tuples, 2.5, 20.0)
        self.assertIsNotNone(a)
        self.assertIsNotNone(b)
        for i in range(3):
            self.assertAlmostEqual(float(a[i]), float(b[i]), places=9)
        np.testing.assert_allclose(a[3], b[3], rtol=0, atol=0)
        np.testing.assert_allclose(a[4], b[4], rtol=0, atol=0)

    def test_mean_upcrossing_period(self):
        pairs = self._series()
        tuples = [_as_tuples(t, z) for t, z in pairs]
        a = pg.mean_upcrossing_period(pairs, 2.5, 20.0)
        b = pg.mean_upcrossing_period(tuples, 2.5, 20.0)
        self.assertIsNotNone(a)
        self.assertAlmostEqual(float(a), float(b), places=12)

    def test_probe_array_direction(self):
        # 平面波向东传播：基线应给出接近 0° 的入射方向
        n_p, spacing = 3, 2.0
        centers = np.array([[i * spacing, j * spacing]
                            for j in range(n_p) for i in range(n_p)],
                           dtype=float)
        tp = 8.0
        k = 2.0 * math.pi / (9.81 * tp * tp / (2.0 * math.pi))
        pairs = []
        for cx, cy in centers:
            t = np.arange(0.0, 900.0, 0.7)
            z = 0.4 * np.sin(2.0 * math.pi * t / tp - k * cx)
            pairs.append((t, z))
        tuples = [_as_tuples(t, z) for t, z in pairs]
        da, db = {}, {}
        a = zc._estimate_probe_array_direction(pairs, centers, tp, diag=da)
        b = zc._estimate_probe_array_direction(tuples, centers, tp, diag=db)
        self.assertEqual(a is None, b is None)
        if a is not None:
            np.testing.assert_allclose(a, b, rtol=0, atol=0)
        for key in ("reason", "n_probe", "d_x", "d_y"):
            self.assertEqual(da.get(key), db.get(key), msg=key)
        self.assertEqual(da.get("lens"), db.get("lens"))
        self.assertEqual(da.get("spans"), db.get("spans"))


class SpectralMergeEquivalenceTests(unittest.TestCase):
    """单次 rfft 的 Hm0/Tp 必须与两次独立 FFT 的结果一致。"""

    def _check(self, amp, period, noise, seed):
        t, z = _synth_probe(0.0, 600, 0.7, amp, period, 0.37, noise=noise, seed=seed)
        z = z - float(np.mean(z))
        merged = zc._spectral_hm0_and_period(t, z, 2.5, 20.0)
        self.assertIsNotNone(merged)
        hm0_m, tp_m = merged
        hm0_ref = zc._spectral_hm0(t, z, 2.5, 20.0)
        tp_ref = zc._spectral_peak_period(t, z, 2.5, 20.0)
        self.assertAlmostEqual(hm0_m, hm0_ref, places=9)
        if tp_ref is None:
            self.assertIsNone(tp_m)
        else:
            self.assertAlmostEqual(tp_m, tp_ref, places=9)

    def test_clean_signal(self):
        self._check(0.5, 8.0, 0.0, 0)

    def test_noisy_signal(self):
        self._check(0.3, 6.5, 0.05, 1)

    def test_long_period(self):
        self._check(0.8, 14.0, 0.02, 2)


if __name__ == "__main__":
    unittest.main(verbosity=2)
