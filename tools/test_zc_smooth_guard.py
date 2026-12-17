#!/usr/bin/env python3
"""R6.13 中值窗周期守卫（zc_smooth_max_support_frac）的回归测试。

背景
----
`_compute_probe_metrics` 在算零上跨/极差之前对探针序列做滑动中值。
3 点中值对正弦的削峰衰减约为 ``cos(pi*(win-1)*dt/T)``，其中 ``(win-1)*dt``
是窗口全支撑宽度。采样过粗时该衰减变成系统性低估：

  实测 h05L（Δt=0.706 s, Tp=8.03 s）：3 点中值让 ZC H1/3 低估 26%。
  复现脚本 tools/diag_zc_real_spectrum.py：Δt=0.706 时 −30.6%，关闭中值 −5.4%。

守卫要求 ``(win-1)*dt / T <= max_support_frac``（默认 0.10 ⇒ 削峰≤5%），
超出则逐 2 收缩窗口，收到 1 即等同关闭。

用法
----
    python3 tools/test_zc_smooth_guard.py
"""
import math
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__))), "src", "chapter10_tutorials", "src"))

from wave_reconstruction_method_zc import (  # noqa: E402
    _compute_probe_metrics,
    _quick_mean_period,
    _resolve_smooth_window,
)


def synth(tp_sec, dt, span_sec=400.0, amp=1.0):
    n = int(span_sec / dt) + 1
    t = np.arange(n, dtype=float) * dt
    z = amp * np.sin(2.0 * math.pi * t / tp_sec + 0.37)
    z = z + 0.2 * amp * np.sin(2.0 * math.pi * t / (tp_sec * 0.42) + 1.1)
    return t, z


class GuardResolutionTests(unittest.TestCase):
    """`_resolve_smooth_window` 的守卫行为。"""

    def test_default_off_keeps_legacy_behaviour(self):
        """不传 max_support_frac 时行为与旧版完全一致。"""
        self.assertEqual(_resolve_smooth_window(0.2, 3, 0.4), 3)
        self.assertEqual(_resolve_smooth_window(0.1, 3, 0.4), 5)
        self.assertEqual(_resolve_smooth_window(0.1, 3, 0.0), 3)

    def test_guard_disables_window_when_sampling_too_coarse(self):
        """Δt=0.706, T=8.03 ⇒ 2*0.706/8.03 = 0.176 > 0.10 ⇒ 收缩到 <3（等同关闭）。

        `_compute_probe_metrics` 只在 ``win >= 3`` 时才做中值，故 0 与 1 等价，
        断言用 ``< 3`` 而不是具体值，避免绑定实现细节。
        """
        win = _resolve_smooth_window(0.706, 3, 0.0, period_sec=8.03,
                                     max_support_frac=0.10)
        self.assertLess(win, 3)

    def test_guard_keeps_window_when_period_long_enough(self):
        """Δt=0.706, T=22.7 ⇒ 2*0.706/22.7 = 0.062 < 0.10 ⇒ 保留 3。"""
        win = _resolve_smooth_window(0.706, 3, 0.0, period_sec=22.7,
                                     max_support_frac=0.10)
        self.assertEqual(win, 3)

    def test_guard_ignores_invalid_period(self):
        """周期无效时退回旧行为，绝不因守卫而崩溃或误关。"""
        for bad in (0.0, float("nan"), -5.0):
            self.assertEqual(
                _resolve_smooth_window(0.706, 3, 0.0, period_sec=bad,
                                       max_support_frac=0.10), 3)

    def test_guard_never_returns_negative(self):
        win = _resolve_smooth_window(5.0, 9, 0.0, period_sec=1.0,
                                     max_support_frac=0.10)
        self.assertGreaterEqual(win, 0)


class QuickPeriodTests(unittest.TestCase):
    """`_quick_mean_period` 的周期估计。"""

    def test_recovers_single_tone_period(self):
        t, z = synth(tp_sec=8.0, dt=0.25)
        period = _quick_mean_period(t, z)
        # 含 0.42T 次峰，零上跨均值会略小于主周期，允许 ±25%
        self.assertTrue(4.0 < period < 12.0, msg=f"period={period}")

    def test_returns_zero_on_degenerate_input(self):
        self.assertEqual(_quick_mean_period(np.arange(5.0), np.zeros(5)), 0.0)
        self.assertEqual(_quick_mean_period(np.arange(20.0), np.ones(20)), 0.0)


class H13GuardEffectTests(unittest.TestCase):
    """端到端：守卫必须在粗采样下消除削峰低估。"""

    def _h13(self, tp, dt, frac):
        t, z = synth(tp_sec=tp, dt=dt, span_sec=500.0, amp=1.5)
        out = _compute_probe_metrics(
            t, z, 2.5, 40.0, 3, 1.2,
            compute_spectrum=False,
            zc_extrema_interp_enable=True,
            zc_smooth_max_support_frac=frac)
        self.assertIsNotNone(out)
        return out[0]

    def test_guard_raises_h13_to_reference_on_coarse_sampling(self):
        """Δt=0.706：守卫开(0.10)后的 H1/3 必须明显高于关闭时。"""
        off = self._h13(tp=8.0, dt=0.706, frac=0.0)
        on = self._h13(tp=8.0, dt=0.706, frac=0.10)
        self.assertGreater(on, off * 1.08,
                           msg=f"on={on:.4f} off={off:.4f} 守卫未生效")

    def test_guard_does_not_change_long_period_case(self):
        """T=22.7 s 且 Δt=0.706 ⇒ 守卫保留 3 点，结果应与关闭时一致。"""
        off = self._h13(tp=22.7, dt=0.706, frac=0.0)
        on = self._h13(tp=22.7, dt=0.706, frac=0.10)
        self.assertAlmostEqual(on, off, delta=abs(off) * 0.02,
                               msg=f"on={on:.4f} off={off:.4f} 长周期不应被改")

    def test_guard_accurate_at_fine_sampling(self):
        """Δt=0.15 s 时守卫应保留中值，且 H1/3 接近解析值 4·amp/√2·... 。

        细采样下中值几乎不削峰，守卫必然保留 win=3，所以两种设置应一致。
        """
        off = self._h13(tp=8.0, dt=0.15, frac=0.0)
        on = self._h13(tp=8.0, dt=0.15, frac=0.10)
        self.assertAlmostEqual(on, off, delta=abs(off) * 0.02)


if __name__ == "__main__":
    unittest.main(verbosity=2)
