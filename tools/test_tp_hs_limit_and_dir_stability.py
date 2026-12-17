#!/usr/bin/env python3
"""R6.33 验证：周期按波高限幅 + 浪向稳定性修复。

三组：
  A. `_tp_hs_bounds` 的上界从 43.8√Hs 收紧到 **13.9√Hs**（steep_min=1/300），
     用来砍掉「低波高 + 十几秒」的谱最低频假峰。
  B. `_fuse_dir_from_calibers` 的**参考分支**改用自身历史 + 离群门控，
     probe 噪声不再能拖走整条浪向。
  C. `_estimate_probe_array_direction` 新增两条物理约束：
     时滞搜索窗 |τ| ≤ d·band_hi/cp_p 与 1/c 自洽性检查。

不启动 rospy：函数均可用 `object.__new__` + 手工注入最小状态调用。
"""
import math
import os
import sys
import types
import unittest

import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
_SRC = os.path.join(os.path.dirname(_HERE), "src", "chapter10_tutorials", "src")
sys.path.insert(0, _SRC)

import wave_reconstruction as WR  # noqa: E402
import wave_reconstruction_method_zc as ZC  # noqa: E402

G = 9.80665


def _make_proc(**kw):
    """构造一个只带融合所需状态的处理对象（不调用 __init__）。"""
    obj = object.__new__(WR.LivoxWaveProcessor)
    obj._cal_dir_cache = {}
    obj.last_udp_dir_deg = float("nan")
    obj.udp_dir_gate_deg = 45.0
    obj.udp_caliber_fresh_sec = 60.0
    for k, v in kw.items():
        setattr(obj, k, v)
    return obj


class TpBoundsTests(unittest.TestCase):
    """A. 波高对周期的上界约束。"""

    def setUp(self):
        self.f = WR.LivoxWaveProcessor._tp_hs_bounds

    def test_upper_bound_is_13p9_sqrt_hs(self):
        """steep_min=1/300 ⇒ T_max = sqrt(2π/(g/300))·√Hs ≈ 13.86√Hs。"""
        for hs in (0.2, 0.5, 1.0, 2.0):
            lo, hi = self.f(hs)
            expect = 13.86 * math.sqrt(hs)
            self.assertAlmostEqual(min(hi, 25.0), min(expect, 25.0), places=1,
                                   msg="Hs=%.2f 上界应≈13.86√Hs" % hs)

    def test_half_metre_cannot_exceed_ten_seconds(self):
        """用户要求：0.5 m 以下不该出现「十几秒」。Hs=0.5 ⇒ T_max≈9.8 s。"""
        _lo, hi = self.f(0.5)
        self.assertLess(hi, 10.0, "Hs=0.5 m 的上界必须 <10 s，实际 %.2f" % hi)
        self.assertGreater(hi, 9.0, "但也不该过严（应≈9.8 s），实际 %.2f" % hi)

    def test_low_hs_blocks_teens(self):
        """Hs=0.15 m 时 12~22 s 的谱边缘假峰必须全部判为无效。"""
        lo, hi = self.f(0.15)
        for tp in (12.85, 14.32, 16.16, 18.55, 21.77):
            self.assertFalse(lo <= tp <= hi,
                             "Hs=0.15/Tp=%.2f 应越界（区间 [%.2f,%.2f]）" % (tp, lo, hi))

    def test_lower_bound_near_breaking(self):
        """下界仍是近破碎判据 2.12√Hs，并与绝对下限 2.5 s 求大。"""
        lo, hi = self.f(2.0)
        self.assertGreaterEqual(lo, 2.5)
        self.assertLess(lo, hi)

    def test_absolute_cap_still_applies(self):
        lo, hi = self.f(20.0)
        self.assertLessEqual(hi, 25.0)

    def test_invalid_hs_falls_back_to_absolute(self):
        for bad in (float("nan"), 0.0, 0.05):
            self.assertEqual(self.f(bad), (2.5, 25.0))

    def test_monotone_in_hs(self):
        prev = None
        for hs in (0.2, 0.4, 0.8, 1.6, 3.2):
            hi = self.f(hs)[1]
            if prev is not None:
                self.assertGreaterEqual(hi, prev - 1e-9)
            prev = hi


class DirFusionTests(unittest.TestCase):
    """B. 浪向融合的稳定性。"""

    def setUp(self):
        # 融合函数里用 rospy.log*_throttle 打诊断；单测无 ROS master，
        # 用桩替掉 WR.rospy 以避免 ROSInitException。
        self._rospy_bak = WR.rospy
        stub = types.SimpleNamespace(
            logwarn_throttle=lambda *a, **k: None,
            loginfo_throttle=lambda *a, **k: None,
        )
        WR.rospy = stub

    def tearDown(self):
        WR.rospy = self._rospy_bak

    def _place(self, obj, **vals):
        t = 1.0e18       # 足够“新鲜”
        obj._cal_dir_cache = {}
        for k, v in vals.items():
            if v is None:
                continue
            obj._cal_dir_cache[k] = (t, float(v))

    def test_probe_garbage_does_not_drag_output(self):
        """probe 乱飘（-73.5°）时，输出应跟随 lse+grad 的一致结论，而非 probe。

        旧实现以 probe 为参考分支，probe 偏差恒为 0 且在 3 点中位里占中间位
        ⇒ 输出被噪声直接决定。这是现场「浪向一直变化」的根因。
        """
        obj = _make_proc()
        obj.last_udp_dir_deg = 2.0
        self._place(obj, dir_probe=-73.5, dir_lse=14.0, dir_grad=179.5)
        got = obj._fuse_dir_from_calibers()
        # 展开后：probe≈286.5（dev -75.5，被门控剔除）、lse=14、grad=-0.5
        self.assertTrue(math.isfinite(got))
        d = abs(((got - 2.0 + 180.0) % 360.0) - 180.0)
        self.assertLess(d, 20.0, "输出偏离参考 %.1f°，应 <20°（got=%.1f）" % (d, got))

    def test_probe_flip_180_does_not_flip_output(self):
        """probe 在 ±180 间跳变不应带动输出翻转。"""
        obj = _make_proc()
        obj.last_udp_dir_deg = 5.0
        for probe in (7.7, -73.5, 73.2, -115.9, 104.7, -85.0, 113.7):
            self._place(obj, dir_probe=probe, dir_lse=14.0, dir_grad=179.6)
            got = obj._fuse_dir_from_calibers()
            self.assertTrue(math.isfinite(got), "probe=%.1f 时不该返回 nan" % probe)
            d = abs(((got - 5.0 + 180.0) % 360.0) - 180.0)
            self.assertLess(d, 20.0,
                            "probe=%.1f ⇒ dir=%.1f，偏离 %.1f° 过大" % (probe, got, d))

    def test_first_frame_uses_probe_as_reference(self):
        """从未发过 UDP 时用 probe 兜底（唯一的 360° 完整口径）。"""
        obj = _make_proc()
        obj.last_udp_dir_deg = float("nan")
        self._place(obj, dir_probe=30.0, dir_lse=31.0, dir_grad=29.5)
        got = obj._fuse_dir_from_calibers()
        self.assertTrue(math.isfinite(got))
        self.assertLess(abs(((got - 30.0 + 180.0) % 360.0) - 180.0), 5.0)

    def test_outlier_gate_rejects_minority(self):
        """两个口径都在门外时，只保留门内的那一个。"""
        obj = _make_proc()
        obj.last_udp_dir_deg = 0.0
        obj.udp_dir_gate_deg = 45.0
        self._place(obj, dir_probe=150.0, dir_lse=14.0, dir_grad=179.0)
        got = obj._fuse_dir_from_calibers()
        self.assertTrue(math.isfinite(got))
        # grad 179 展开到 -1；lse 14；probe 150 被剔除 ⇒ 中位 ≈ 6.5
        self.assertLess(abs(((got - 6.5 + 180.0) % 360.0) - 180.0), 10.0,
                        "got=%.1f" % got)

    def test_all_outliers_but_consistent_is_accepted(self):
        """三口径一致地偏离参考 → 这是真实转向，应接受。"""
        obj = _make_proc()
        obj.last_udp_dir_deg = 0.0
        self._place(obj, dir_probe=100.0, dir_lse=100.5, dir_grad=100.2)
        got = obj._fuse_dir_from_calibers()
        self.assertTrue(math.isfinite(got), "一致的真实转向不该被 hold")
        self.assertLess(abs(((got - 100.0 + 180.0) % 360.0) - 180.0), 5.0)

    def test_all_outliers_inconsistent_returns_nan(self):
        """全部离群且互相矛盾 → 返回 NaN，上层 hold 上次值。"""
        obj = _make_proc()
        obj.last_udp_dir_deg = 0.0
        obj.udp_dir_gate_deg = 30.0
        # devs: probe=+100(门外)、lse 140→展开成 -40(门外)、grad=60(门外)
        self._place(obj, dir_probe=100.0, dir_lse=140.0, dir_grad=60.0)
        got = obj._fuse_dir_from_calibers()
        self.assertFalse(math.isfinite(got), "互相矛盾时应 hold（NaN），got=%.1f" % got)

    def test_empty_cache_returns_nan(self):
        obj = _make_proc()
        self.assertFalse(math.isfinite(obj._fuse_dir_from_calibers()))

    def test_stale_values_dropped(self):
        """超过 udp_caliber_fresh_sec 的口径必须被剔除。"""
        obj = _make_proc()
        obj.last_udp_dir_deg = 0.0
        obj.udp_caliber_fresh_sec = 10.0
        import time as _t
        old = _t.time() - 1000.0
        obj._cal_dir_cache = {
            "dir_probe": (old, 100.0),
            "dir_lse": (old, 100.0),
            "dir_grad": (old, 100.0),
        }
        self.assertFalse(math.isfinite(obj._fuse_dir_from_calibers()))


class ProbeDirPhysicsTests(unittest.TestCase):
    """C. 探针阵列测向的物理约束。"""

    @staticmethod
    def _synthetic(centers, tau_x, tau_y, n=1200, dt=0.15, t0=0.0, amp=0.06):
        """按给定的正交基线时滞构造两列相干的探针序列。"""
        t = t0 + np.arange(n) * dt
        out = []
        for cx, cy in centers:
            z = amp * np.sin(2 * math.pi * 0.15 * (t - tau_x * cx - tau_y * cy))
            out.append((t.copy(), z))
        return out

    def test_consistent_solution_is_accepted_or_rejected_predictably(self):
        """给一组物理自洽的时滞，(τx/Δx, τy/Δy) 应满足 1/c 落在带内。"""
        centers = np.array([[0.0, 0.0], [7.0, 0.0], [0.0, 7.0]])
        # Tp=6.6 s ⇒ cp_p=10.3 m/s，取 c=10.3：τ = d·cosθ/c
        # θ=45° ⇒ τx=τy=7·0.707/10.3=0.48 s
        tp = 6.6
        cp = G * tp / (2 * math.pi)
        tau = 7.0 * math.cos(math.radians(45)) / cp
        series = self._synthetic(centers, tau / 7.0, tau / 7.0)
        diag = {}
        res = ZC._estimate_probe_array_direction(
            series, centers, tp, min_span_sec=60.0, min_corr=0.3, diag=diag)
        # 允许“无解”，但若有解，参数必须落在物理窗内
        if res is not None:
            self.assertTrue(diag.get("u_mag", 0) > 0)
            lo, hi = diag["u_win"]
            self.assertTrue(lo <= diag["u_mag"] <= hi)

    def test_absurd_lag_is_rejected(self):
        """时滞远超物理上限（如 10 s 对 7 m 基线）必须无解。"""
        centers = np.array([[0.0, 0.0], [7.0, 0.0], [0.0, 7.0]])
        tp = 5.0
        series = self._synthetic(centers, 1.4, 1.4)      # |τ| 上限约 0.36 s
        diag = {}
        res = ZC._estimate_probe_array_direction(
            series, centers, tp, min_span_sec=60.0, min_corr=0.05, diag=diag)
        self.assertIsNone(res, "荒谬时滞应被拒绝，diag=%s" % diag)

    def test_phase_speed_window_recorded(self):
        """诊断必须记录 cp_p / 时滞上限 / 1-c 窗口，便于现场核对。"""
        centers = np.array([[0.0, 0.0], [7.0, 0.0], [0.0, 7.0]])
        series = self._synthetic(centers, 0.05, 0.05)
        diag = {}
        ZC._estimate_probe_array_direction(
            series, centers, 6.0, min_span_sec=60.0, min_corr=0.3, diag=diag)
        self.assertIn("cp_p", diag)
        self.assertIn("lag_lim", diag)
        self.assertEqual(len(diag["lag_lim"]), 2)
        # 时滞上限必须远小于旧的硬编码 12 s
        self.assertLess(max(diag["lag_lim"]), 6.0)

    def test_lag_limit_grows_with_shorter_tp(self):
        """lag_lim = band_hi·d/cp_p，cp_p ∝ Tp ⇒ Tp 越短时滞上限越大。"""
        centers = np.array([[0.0, 0.0], [7.0, 0.0], [0.0, 7.0]])
        series = self._synthetic(centers, 0.05, 0.05)
        d5, d20 = {}, {}
        ZC._estimate_probe_array_direction(
            series, centers, 5.0, min_span_sec=60.0, min_corr=0.3, diag=d5)
        ZC._estimate_probe_array_direction(
            series, centers, 20.0, min_span_sec=60.0, min_corr=0.3, diag=d20)
        self.assertGreater(max(d5["lag_lim"]), max(d20["lag_lim"]))
        # 两者都必须远小于旧的硬编码 12 s
        self.assertLess(max(d5["lag_lim"]), 6.0)
        self.assertLess(max(d20["lag_lim"]), 6.0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
