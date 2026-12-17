#!/usr/bin/env python3
"""R6.34 验证：LSE 方向放开到 0~360°（迎浪 180° / 随浪 0°）。

四组：
  A. `_span` 语义：`dir_full_circle=True` 时输出可落在 (180, 360)；
     为 False 时严格落在 [0, 180)。
  B. **旋转等变性**（最硬的判据）：点云绕 z 轴转 180°（x,y → −x,−y）在数学上
     精确等价于「真实传播方向 +180°」——`_design` 只通过 s = x·cosθ + y·sinθ
     依赖 x,y，预处理也全部旋转等变。所以 360° 模式必须精确 +180°。
  C. 内部一致性：360° 折回 180° 必须等于 180° 模式的结果（同输入）。
  D. 融合层：`dir_lse` 在 360° 模式下按 360° 完整口径参与融合，不再被
     mod180 折叠。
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

import wave_reconstruction_method_lse_spec as L  # noqa: E402
import wave_reconstruction as WR  # noqa: E402
from wave_reconstruction_method_dir_lse import _design  # noqa: E402

G = 9.80665


# ─────────────────────── 合成一个已知方向的波面 ───────────────────────
def make_surface(theta_deg, hs=0.8, tp=8.0, n_frames=180, dt=0.5,
                 n_pts=60, seed=7, span=7.0, noise=0.01):
    """按深水色散造多频随机波面采样，返回 (N,4) = [t,x,y,z]。"""
    rng = np.random.default_rng(seed)
    t = np.arange(n_frames) * dt
    om_p = 2 * math.pi / tp
    om = om_p * np.linspace(0.6, 2.2, 12)
    # 目标方差 Hs²/16
    amp = np.sqrt(2.0 * (hs ** 2 / 16.0) / om.size) * np.ones(om.size)
    ks = om * om / G
    ph0 = rng.uniform(0, 2 * math.pi, om.size)
    th = math.radians(theta_deg)
    rows = []
    for tk in t:
        x = rng.uniform(-span, span, n_pts)
        y = rng.uniform(-span, span, n_pts)
        s = x * math.cos(th) + y * math.sin(th)
        z = np.zeros(n_pts)
        for j in range(om.size):
            z += amp[j] * np.cos(om[j] * tk - ks[j] * s + ph0[j])
        z += noise * rng.normal(size=n_pts)
        blk = np.empty((n_pts, 4))
        blk[:, 0] = tk
        blk[:, 1] = x
        blk[:, 2] = y
        blk[:, 3] = z
        rows.append(blk)
    return np.vstack(rows)


def run(smp, full_circle):
    L._DIR_CACHE["t"] = -1e18
    L._DIR_CACHE["dir_deg"] = None
    L._DIR_CACHE["span"] = 0.0
    L._SIGMA_CACHE["t"] = -1e18
    L._SIGMA_CACHE["sigma"] = None
    return L.estimate_lse_spectrum(
        smp, window_sec=90.0, decim_hz=1.0, fmin=0.03, fmax=0.5,
        dir_window_sec=90.0, dir_decim_hz=5.0, dir_cache_enable=False,
        sigma_enable=False, nf_max=60, static_remove_cell_m=1.0,
        point_noise_remove=False, dir_full_circle=bool(full_circle))


def circ(a, b, span=360.0):
    h = 0.5 * span
    return abs((float(a) - float(b) + h) % span - h)


class FullCircleRangeTests(unittest.TestCase):
    """A. 输出值域。"""

    def test_360_mode_reaches_second_half(self):
        """真值 225°：360° 模式必须落在 (180,360)，180° 模式不可能。"""
        smp = make_surface(225.0)
        r360 = run(smp, True)
        self.assertTrue(np.isfinite(r360["dir_deg"]), "360° 模式应有效")
        self.assertGreater(r360["dir_deg"], 180.0,
                           "真值 225° 时输出应 >180°，实际 %.2f" % r360["dir_deg"])
        self.assertLess(circ(r360["dir_deg"], 225.0), 15.0)

    def test_180_mode_stays_below_180(self):
        for th in (45.0, 225.0):
            r = run(make_surface(th), False)
            if np.isfinite(r["dir_deg"]):
                self.assertLess(r["dir_deg"], 180.0,
                                "180° 模式输出必须 <180°，实际 %.2f" % r["dir_deg"])


class RotationEquivarianceTests(unittest.TestCase):
    """B. 绕 z 转 180° ⇒ 真实传播方向 +180°。"""

    def test_dir_shifts_exactly_180(self):
        smp = make_surface(45.0)
        rot = smp.copy()
        rot[:, 1] = -smp[:, 1]
        rot[:, 2] = -smp[:, 2]
        a = run(smp, True)
        b = run(rot, True)
        self.assertTrue(np.isfinite(a["dir_deg"]) and np.isfinite(b["dir_deg"]))
        self.assertLess(circ(b["dir_deg"], a["dir_deg"] + 180.0), 2.0,
                        "旋转 180° 后 %0.2f° 应变为 %.2f°，实际 %.2f°"
                        % (a["dir_deg"], a["dir_deg"] + 180.0, b["dir_deg"]))

    def test_rss_invariant_under_rotation(self):
        smp = make_surface(45.0)
        rot = smp.copy()
        rot[:, 1] = -smp[:, 1]
        rot[:, 2] = -smp[:, 2]
        a = run(smp, True)["rss_norm"]
        b = run(rot, True)["rss_norm"]
        self.assertLess(abs(a - b) / max(a, 1e-12), 1e-2,
                        "RSS 应对旋转不变：%.6f vs %.6f" % (a, b))

    def test_180_mode_cannot_distinguish(self):
        """对照：180° 模式下旋转 180° 后**无法**恢复正确值。

        真值 45° 与 225° 在 180° 域里是同一条直线（都是 45），但恰好
        225° 的数据用 180° 模型拟合不出来——它会给一个明显错误的角度
        （实测 2.95°，误差 42°），或者 RSS 超限直接 NaN。
        两种结果都证明「180° 模式丢失了 180° 信息」。
        """
        smp = make_surface(45.0)
        rot = smp.copy()
        rot[:, 1] = -smp[:, 1]
        rot[:, 2] = -smp[:, 2]
        b = run(rot, False)
        if np.isfinite(b["dir_deg"]):
            self.assertGreater(circ(b["dir_deg"], 45.0, 180.0), 10.0,
                               "180° 模式对 225° 输入应给错误解，实际 %.2f°"
                               % b["dir_deg"])


class InternalConsistencyTests(unittest.TestCase):
    """C. 360° 折回 180° == 180° 模式。"""

    def test_fold_matches(self):
        for th in (10.0, 100.0, 170.0):
            smp = make_surface(th, seed=11)
            r1 = run(smp, False)
            r2 = run(smp, True)
            if not (np.isfinite(r1["dir_deg"]) and np.isfinite(r2["dir_deg"])):
                continue
            self.assertLess(circ(r2["dir_deg"] % 180.0, r1["dir_deg"], 180.0), 3.0,
                            "theta=%.0f: 180=%.2f 360=%.2f"
                            % (th, r1["dir_deg"], r2["dir_deg"]))

    def test_span_parameter_reaches_design_matrix(self):
        """真值 200°，180° 模式的 RSS 必然显著劣于 360° 模式（同一角度处）。"""
        smp = make_surface(200.0, seed=5)
        r1 = run(smp, False)
        r2 = run(smp, True)
        # 360° 能找到 200°；180° 只能找 20°，残差应更大（若它还能出值）
        if np.isfinite(r1["rss_norm"]) and np.isfinite(r2["rss_norm"]):
            self.assertGreaterEqual(r1["rss_norm"], r2["rss_norm"] * 0.99)


class FusionWiringTests(unittest.TestCase):
    """D. 融合层把 dir_lse 当 360° 完整口径。"""

    def setUp(self):
        self._rospy_bak = WR.rospy
        WR.rospy = types.SimpleNamespace(
            logwarn_throttle=lambda *a, **k: None,
            loginfo_throttle=lambda *a, **k: None)

    def tearDown(self):
        WR.rospy = self._rospy_bak

    def _proc(self, **kw):
        obj = object.__new__(WR.LivoxWaveProcessor)
        obj._cal_dir_cache = {}
        obj.last_udp_dir_deg = float("nan")
        obj.udp_dir_gate_deg = 45.0
        obj.udp_caliber_fresh_sec = 60.0
        for k, v in kw.items():
            setattr(obj, k, v)
        return obj

    def _place(self, obj, **vals):
        t = 1.0e18
        obj._cal_dir_cache = {k: (t, float(v)) for k, v in vals.items() if v is not None}

    def test_lse_360_not_folded(self):
        """dir_lse=200° 且 grad 与之矛盾时，360° 模式下 lse 不被折到 20°。"""
        obj = self._proc(lse_spec_dir_full_circle=True)
        self._place(obj, dir_lse=200.0)
        got = obj._fuse_dir_from_calibers()
        self.assertLess(circ(got, 200.0), 2.0,
                        "360° 模式下 dir_lse=200 应原样输出，实际 %.1f" % got)

    def test_lse_mod180_folded_when_ref_available(self):
        """关闭 360° 后，dir_lse=200° **在有历史参考时**会被折到 0° 附近。

        注意：没有参考（ref=None）时**无法** 消歧 —— 单凭一个 mod180 值
        不知道是 20° 还是 200°。这不是 bug，而是 mod180 的本质。
        """
        obj = self._proc(lse_spec_dir_full_circle=False)
        obj.last_udp_dir_deg = 5.0
        self._place(obj, dir_lse=200.0)
        got = obj._fuse_dir_from_calibers()
        self.assertLess(circ(got, 20.0, 360.0), 2.0,
                        "有关参考时 dir_lse=200 应折到 20°，实际 %.1f" % got)

    def test_lse_mod180_no_ref_cannot_disambiguate(self):
        """对照：无参考时 mod180 值原样输出（无法消歧，符合物理）。"""
        obj = self._proc(lse_spec_dir_full_circle=False)
        self._place(obj, dir_lse=200.0)
        got = obj._fuse_dir_from_calibers()
        self.assertTrue(math.isfinite(got))

    def test_first_frame_reference_uses_lse(self):
        """首帧无历史时，参考应优先取 dir_lse（可靠 360° 源），而非 probe。"""
        obj = self._proc(lse_spec_dir_full_circle=True)
        self._place(obj, dir_lse=181.0, dir_probe=2.0)
        got = obj._fuse_dir_from_calibers()
        self.assertLess(circ(got, 181.0), 5.0,
                        "首帧应跟 lse(181°)，实际 %.1f" % got)

    def test_grad_still_mod180(self):
        """dir_grad 仍是真二义，必须能被折到 lse 所在分支。"""
        obj = self._proc(lse_spec_dir_full_circle=True)
        obj.last_udp_dir_deg = 180.0
        self._place(obj, dir_lse=181.0, dir_grad=1.0)   # grad 的 1° == 181°
        got = obj._fuse_dir_from_calibers()
        self.assertLess(circ(got, 181.0), 5.0,
                        "grad 应折到 181° 分支，实际 %.1f" % got)


class DocAndParamTests(unittest.TestCase):
    def test_param_declared(self):
        with open(os.path.join(_SRC, "wave_reconstruction.py"), encoding="utf-8") as f:
            src = f.read()
        self.assertIn("~lse_spec_dir_full_circle", src)
        self.assertIn("lse_spec_dir_full_circle", src)

    def test_no_leftover_mod180_in_dir_scan(self):
        """方向扫描**可执行代码**里不应再有硬编码 180 取模。

        用 AST 取所有 BinOp/AugAssign 的实际操作符，避免被 docstring 或注释里
        的描述文字干扰。
        """
        import ast
        path = os.path.join(_SRC, "wave_reconstruction_method_lse_spec.py")
        with open(path, encoding="utf-8") as f:
            tree = ast.parse(f.read())
        bad = []
        for node in ast.walk(tree):
            if isinstance(node, ast.BinOp) and isinstance(node.op, ast.Mod):
                r = node.right
                if isinstance(r, ast.Constant) and r.value == 180.0:
                    bad.append(("BinOp%%", node.lineno))
            if isinstance(node, ast.AugAssign) and isinstance(node.op, ast.Mod):
                r = node.value
                if isinstance(r, ast.Constant) and r.value == 180.0:
                    bad.append(("AugAssign%%", node.lineno))
            # arange(0.0, 180.0, ...) 这类硬编码半周扫描
            if (isinstance(node, ast.Call)
                    and isinstance(node.func, ast.Attribute)
                    and node.func.attr == "arange"
                    and len(node.args) >= 2
                    and isinstance(node.args[1], ast.Constant)
                    and node.args[1].value == 180.0):
                bad.append(("arange180", node.lineno))
        self.assertEqual(bad, [], "仍有旧 mod180 代码：%s" % bad)

    def test_launch_exposes_arg(self):
        lp = os.path.join(os.path.dirname(_SRC), "launch",
                          "wave_reconstruction.launch")
        with open(lp, encoding="utf-8") as f:
            src = f.read()
        self.assertIn('name="lse_spec_dir_full_circle"', src)


if __name__ == "__main__":
    unittest.main(verbosity=2)
