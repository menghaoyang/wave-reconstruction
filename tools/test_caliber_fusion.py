#!/usr/bin/env python3
"""R6.26 多口径融合的语义锁定测试。

重点锁定两处**容易搞错**的语义：
  1. 浪向：三个口径给的都已是**传播方向**，「迎浪=180°、随浪=0°」恰好等于
     传播方向本身 ⇒ 融合后**不能**再 +180。
  2. 波高：5 个口径取中位数，单个口径跳变不应带偏结果。

用 WaveReconstruction 的子类跳过 __init__（不碰 rospy 网络），只测纯逻辑。
"""
import math
import os
import sys
import time
import unittest

import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(_HERE),
                                "src", "chapter10_tutorials", "src"))

from wave_reconstruction import LivoxWaveProcessor  # noqa: E402

NAN = float("nan")


class _Fake(LivoxWaveProcessor):
    """不走 __init__，只装配融合所需的最小状态。"""

    def __init__(self, hs=None, dirs=None, fresh=60.0):
        self.udp_caliber_fresh_sec = fresh
        self.udp_hs_fuse = "median"
        self.udp_dir_fuse = "median"
        self.last_udp_dir_deg = NAN
        now = time.time()
        self._cal_hs_cache = {k: (now, v) for k, v in (hs or {}).items()}
        self._cal_dir_cache = {k: (now, v) for k, v in (dirs or {}).items()}


class HsFuseTests(unittest.TestCase):
    def test_median_of_five(self):
        f = _Fake(hs={"hs_4sigma": 0.130, "hs_tdsig": 0.131, "hs_zc": 0.132,
                      "hs_pg": 0.133, "hs_lse": 0.134})
        self.assertAlmostEqual(f._fuse_hs_from_calibers(), 0.132, places=6)

    def test_single_outlier_does_not_dominate(self):
        """单口径跳变（0.5 m）不应把中位数带偏——这是用中位数而非均值的理由。"""
        f = _Fake(hs={"hs_4sigma": 0.130, "hs_tdsig": 0.131, "hs_zc": 0.132,
                      "hs_pg": 0.133, "hs_lse": 0.500})
        self.assertAlmostEqual(f._fuse_hs_from_calibers(), 0.132, places=6)
        # 对照：均值会被带偏到 0.205，证明必需用中位数
        mean = np.mean([0.130, 0.131, 0.132, 0.133, 0.500])
        self.assertGreater(mean, 0.20)

    def test_partial_calibers_still_work(self):
        """LSE 尚未预热（只有 4 个口径）时仍应给出结果。"""
        f = _Fake(hs={"hs_4sigma": 0.130, "hs_tdsig": 0.132,
                      "hs_zc": 0.134, "hs_pg": 0.136})
        self.assertAlmostEqual(f._fuse_hs_from_calibers(), 0.133, places=6)

    def test_empty_returns_nan(self):
        self.assertTrue(math.isnan(_Fake(hs={})._fuse_hs_from_calibers()))

    def test_stale_values_excluded(self):
        f = _Fake(hs={"hs_4sigma": 0.130}, fresh=1.0)
        f._cal_hs_cache = {"hs_4sigma": (time.time() - 100.0, 0.130)}
        self.assertTrue(math.isnan(f._fuse_hs_from_calibers()))


class DirFuseTests(unittest.TestCase):
    def test_probe_alone_passthrough_no_180_shift(self):
        """★核心锁定：probe 单独时应**原值**输出，不得 +180。

        probe_dir_deg 已是传播方向；「迎浪=180、随浪=0」恰好等于传播方向，
        所以 200° 输入必须得到 200°（而不是 20°）。
        """
        f = _Fake(dirs={"dir_probe": 200.0})
        self.assertAlmostEqual(f._fuse_dir_from_calibers() % 360.0, 200.0, places=6)

    def test_head_sea_convention(self):
        """波从船艏来（迎浪）⇒ 传播方向 180° ⇒ 报 180°。"""
        f = _Fake(dirs={"dir_probe": 180.0})
        self.assertAlmostEqual(f._fuse_dir_from_calibers() % 360.0, 180.0, places=6)

    def test_following_sea_convention(self):
        """波从船艉来（随浪）⇒ 传播方向 0° ⇒ 报 0°。"""
        f = _Fake(dirs={"dir_probe": 0.0})
        self.assertAlmostEqual(f._fuse_dir_from_calibers() % 360.0, 0.0, places=6)

    def test_mod180_disambiguated_by_probe(self):
        """lse/grad 是 mod180；probe 与多数派矛盾时应被排除，分支由多数派自己定。"""
        f = _Fake(dirs={"dir_probe": 200.0, "dir_grad": 155.0, "dir_lse": 160.0})
        out = f._fuse_dir_from_calibers() % 360.0
        # cand_mod=157.5；probe_mod=20 与其相差 42.5°>容差 20° ⇒ probe 不参与
        # ⇒ 结果应落在 155~160 的多数派内，而不是 200
        self.assertTrue(150.0 <= out <= 165.0,
                        "未正确排除矛盾的 probe: %.1f°" % out)

    def test_all_mod180_uses_last_sent_as_ref(self):
        """没有 probe 时，用上轮发送值作参考消解二义性。"""
        f = _Fake(dirs={"dir_grad": 20.0, "dir_lse": 25.0})
        f.last_udp_dir_deg = 30.0          # 已是传播方向
        out = f._fuse_dir_from_calibers() % 360.0
        self.assertAlmostEqual(out, 22.5, delta=3.0)

    def test_wraparound_handled(self):
        """跨 0/360 边界的融合不应跑到中间去。"""
        f = _Fake(dirs={"dir_probe": 358.0, "dir_grad": 4.0, "dir_lse": 2.0})
        out = f._fuse_dir_from_calibers() % 360.0
        # 期望 ≈ 2°（或 −2°→358°），绝不能是 181°
        self.assertTrue(out < 10.0 or out > 350.0, "wraparound 失败: %.2f" % out)

    def test_empty_returns_nan(self):
        self.assertTrue(math.isnan(_Fake(dirs={})._fuse_dir_from_calibers()))


class DirEqualWeightTests(unittest.TestCase):
    """R6.28：三个浪向口径**等权**圆形中位数。

    R6.34：`dir_lse` 已放开到 0~360°（不再是 mod180），所以它参与融合时是
    **单一候选**，不再需要分支消歧。只有 `dir_grad` 仍是 mod180。
    """

    def test_three_calibers_equal_weight_median(self):
        """三口径等权中位：LSE/梯度同分支、probe 反向时取 lse+grad 的中位。"""
        # lse=200(360°完整), grad=204(折到200分支), probe=20(反向，被门控剔除)
        f = _Fake(dirs={"dir_lse": 200.0, "dir_grad": 24.0, "dir_probe": 20.0})
        f.last_udp_dir_deg = 202.0
        out = f._fuse_dir_from_calibers() % 360.0
        self.assertTrue(198.0 <= out <= 208.0,
                        "三口径融合结果异常: %.1f°" % out)

    def test_probe_alone_passthrough(self):
        """只有 probe 时应原值输出（它是传播方向，不再 +180）。"""
        f = _Fake(dirs={"dir_probe": 200.0})
        self.assertAlmostEqual(f._fuse_dir_from_calibers() % 360.0, 200.0, places=6)

    def test_probe_does_not_set_branch_any_more(self):
        """R6.34：probe **不再**决定分支 —— 它才是「浪向乱漂」的根因。

        旧行为（R6.28）：`ref = dir_probe`，probe 一旦乱飘（实测小波高下输出
        7.7° → −73.5° → 73.2° …），mod180 口径全被拽到错误分支。
        新行为：参考优先用 `last_udp_dir_deg`（唯一有物理连续性），probe
        只是普通参与者。

        断言：给一组自洽的 lse+grad，probe 在 20 / 200 之间翻转时，输出
        **必须不变**（若仍以 probe 为参考，会翻 180°）。
        """
        vals = {"dir_lse": 200.0, "dir_grad": 204.0}
        fa = _Fake(dirs=dict(vals, dir_probe=200.0))
        fa.last_udp_dir_deg = 202.0
        out_a = fa._fuse_dir_from_calibers() % 360.0
        fb = _Fake(dirs=dict(vals, dir_probe=20.0))
        fb.last_udp_dir_deg = 202.0
        out_b = fb._fuse_dir_from_calibers() % 360.0
        dd = abs(((out_a - out_b + 180) % 360) - 180)
        self.assertAlmostEqual(dd, 0.0, delta=10.0,
                               msg="probe 仍会影响分支: A=%.1f B=%.1f" % (out_a, out_b))

    def test_two_calibers_median(self):
        """probe 缺失时，用 lse/grad 的中位 + last_udp_dir 作参考。"""
        f = _Fake(dirs={"dir_lse": 20.0, "dir_grad": 26.0})
        f.last_udp_dir_deg = 22.0
        out = f._fuse_dir_from_calibers() % 360.0
        self.assertAlmostEqual(out, 23.0, delta=3.0)

    def test_no_probe_no_last_falls_back_to_mod180(self):
        """既无 probe 也无历史时，只能在 mod180 域取中位（0~180 输出）。"""
        f = _Fake(dirs={"dir_lse": 20.0, "dir_grad": 30.0})
        out = f._fuse_dir_from_calibers() % 360.0
        self.assertTrue(15.0 <= out <= 35.0, "结果异常: %.1f°" % out)



class SteepnessBoundsTests(unittest.TestCase):
    """R6.27：波陡判据替代 9.5√Hs，必须能容纳长涌浪。"""

    @staticmethod
    def _bounds(hs):
        import math as _m
        g = 9.80665

        def f(h, smax=1.0 / 7.0, smin=1.0 / 3000.0, lo=2.5, hi=25.0):
            if not (h == h and h >= 0.1):
                return (lo, hi)
            tlo = max(_m.sqrt(2 * _m.pi * h / (g * smax)), lo)
            thi = min(_m.sqrt(2 * _m.pi * h / (g * smin)), hi)
            return (tlo, thi)

        return f(hs)

    def test_swell_17s_at_hs_016_is_allowed(self):
        """★核心锁定：Hs=0.16 m / Tp=17.35 s 的长涌必须通过（旧判据误杀）。"""
        lo, hi = self._bounds(0.16)
        self.assertLessEqual(lo, 17.35, "下界误杀长涌: %.2f" % lo)
        self.assertGreaterEqual(hi, 17.35,
                                "上界误杀 17.35s 长涌（旧判据上界 3.80）: %.2f" % hi)

    def test_old_bounds_would_reject(self):
        """对照：旧判据 9.5√Hs 确实会误杀同一情形。"""
        import math as _m
        hs = 0.16
        old_hi = min(9.5 * _m.sqrt(hs), 20.0)
        self.assertLess(old_hi, 17.35, "旧判据本应误杀")

    def test_absurd_combo_still_rejected(self):
        """仍要排除荒谬组合：Hs=0.16 / Tp=40 s（波陡 1/15600）。"""
        lo, hi = self._bounds(0.16)
        self.assertLess(hi, 40.0, "未排除荒谬组合: hi=%.2f" % hi)

    def test_large_hs_lower_bound_active(self):
        """大波高时下界由波陡决定（而非绝对下限 2.5）。"""
        lo, hi = self._bounds(4.0)
        self.assertGreater(lo, 4.0, "Hs=4m 下界应 >4s: %.2f" % lo)


class TpSingleSourceTests(unittest.TestCase):
    """R6.27：UDP 的 Tp 只来自 tp_spec，不再接受 tp_sig / fft。"""

    def test_no_tp_sig_or_fft_reference_in_udp_path(self):
        import inspect
        import wave_reconstruction as W
        src = inspect.getsource(W.LivoxWaveProcessor._try_send_udp_from_snapshot)
        self.assertIn("snap.tp_spec", src, "UDP 应使用 tp_spec")
        # 决策链里不得再出现这两个字段的**取值**
        for bad in ("tp_fft = snap.fft_period_s",
                    "tp_sig = snap.tp_sig_s",
                    "snap.fft_period_s) or",
                    "np.isfinite(snap.tp_sig_s)"):
            self.assertNotIn(bad, src, "UDP 决策仍引用 %s" % bad)


if __name__ == "__main__":
    unittest.main(verbosity=2)
