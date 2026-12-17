#!/usr/bin/env python3
"""R5.9 Task3：lse_spec 的 sigma_enable 开关（关掉跨窗 bootstrap 提速）。

判定标准（spec §3.6）：关掉后
  - sigma_deg 为 NaN，valid 仍为 True；
  - dir_deg 差 <=0.05°，hm0 相对差 <=0.5%；
  - 耗时 <= 开启时的 70%（实测约 63%，留余量防机器抖动）。
"""
import math
import os
import sys
import time
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "src", "chapter10_tutorials", "src"))

from wave_reconstruction_method_lse_spec import estimate_lse_spectrum  # noqa: E402

G_ = 9.81


def synth(n_pts=36, rate=2.0, dur=130.0, hs=4.0, length=6.0, seed=1, dir_deg=45.0):
    """36 点 × 2 Hz × 130 s，双峰线谱（Tp1=5.1√Hs，Tp2=2Tp1）。"""
    rng = np.random.default_rng(seed)
    tp1 = 5.1 * math.sqrt(hs)
    periods = np.linspace(tp1 * 1.35, 2.0 * tp1 * 0.75, 10)
    amps = np.full(10, hs / 4.0 / math.sqrt(10.0))
    phases = rng.uniform(0.0, 2.0 * math.pi, 10)
    th = math.radians(dir_deg)
    rows = []
    for k in range(int(dur * rate)):
        t = k / rate
        xs = rng.uniform(-length / 2, length / 2, n_pts)
        ys = rng.uniform(-length / 2, length / 2, n_pts)
        z = np.zeros(n_pts)
        for amp, period, phase in zip(amps, periods, phases):
            w = 2.0 * math.pi / period
            kk = w * w / G_
            z += amp * np.sin(kk * (xs * math.cos(th) + ys * math.sin(th)) - w * t + phase)
        rows.extend((t, float(xs[i]), float(ys[i]), float(z[i])) for i in range(n_pts))
    return np.asarray(rows, dtype=np.float64)


BASE = dict(window_sec=120.0, decim_hz=1.0, fmin=0.03, fmax=0.50, taper="hann",
            scan_step_deg=6.0, golden_tol_deg=0.1, rss_invalid=0.6,
            dir_decim_hz=2.0, dir_window_sec=90.0, tp_ratio=2.0,
            band_halfwidth=1.35, band_adaptive=True, scan_coarse_decim=3)


class SigmaSwitchTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.samples = synth()

    def _run(self, sigma_enable):
        # R6.22：本文件测的是 **σ 开关本身的成本**，必须排除新增的「σ_θ 降频
        # 缓存」干扰（否则 sigma=on 的第二次调用会复用上轮 σ，让 off 不再更快）。
        # 故每次调用前清缓存，并用 sigma_min_interval_sec=0 显式关闭降频。
        # 降频本身的正确性由 test_caliber_accuracy_fixes 的
        # `test_sigma_cache_reuses_within_interval` 覆盖。
        import wave_reconstruction_method_lse_spec as _m
        best = None
        for _ in range(2):
            _m._SIGMA_CACHE["t"] = -1e18
            _m._SIGMA_CACHE["sigma"] = None
            t0 = time.perf_counter()
            out = estimate_lse_spectrum(
                self.samples, sigma_enable=sigma_enable,
                sigma_min_interval_sec=0.0, **BASE)
            dt = time.perf_counter() - t0
            if best is None or dt < best[0]:
                best = (dt, out)
        return best

    def test_sigma_off_is_nan_and_still_valid(self):
        _, off = self._run(False)
        self.assertTrue(off["valid"])
        self.assertTrue(math.isnan(off["sigma_deg"]))

    def test_sigma_off_preserves_direction_and_hm0(self):
        _, on = self._run(True)
        _, off = self._run(False)
        self.assertLessEqual(abs(off["dir_deg"] - on["dir_deg"]), 0.05)
        self.assertLessEqual(abs(off["hm0_m"] - on["hm0_m"]) / on["hm0_m"], 0.005)
        self.assertLessEqual(abs(off["tp_s"] - on["tp_s"]) / on["tp_s"], 0.02)

    def test_sigma_off_is_faster(self):
        dt_on, _ = self._run(True)
        dt_off, _ = self._run(False)
        self.assertLessEqual(dt_off, 0.70 * dt_on,
                             f"sigma off {dt_off*1000:.0f} ms vs on {dt_on*1000:.0f} ms")


if __name__ == "__main__":
    unittest.main()
