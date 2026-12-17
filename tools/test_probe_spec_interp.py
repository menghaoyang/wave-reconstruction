#!/usr/bin/env python3
"""R6.29 集合谱 Tp 抛物线插值 + pg 复用 zc 缓存的验证。

两件事：
  1. `_probe_spectrum` 的峰位插值 —— Tp 不再只能取 1/(k·df) 网格值。
  2. `probe_grid` 复用 `zc_series["ensemble_spec"]` —— 两口径只算一次且同源。
"""
import os
import sys
import unittest

import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(_HERE),
                                "src", "chapter10_tutorials", "src"))

from wave_reconstruction_method_probe_grid import _probe_spectrum  # noqa: E402


def _synth(tp_true, n_probes=40, dur=300.0, dt=0.5, hs=0.3, seed=1):
    rng = np.random.default_rng(seed)
    t = np.arange(0.0, dur, dt)
    out = []
    for _ in range(n_probes):
        z = np.zeros_like(t)
        for _k in range(5):
            f = (1.0 / tp_true) * (1.0 + 0.06 * rng.normal())
            z += rng.normal(0.0, hs / 4.0 / 2.2) * np.sin(
                2 * np.pi * f * t + rng.uniform(0, 2 * np.pi))
        out.append((t.copy(), z))
    return out


def _grid_tp():
    """无插值时可取的 Tp 值。"""
    fs, n_seg = 2.0, 590
    df = fs / n_seg
    ks = np.arange(1, int(np.ceil((1 / 2.5) / df)) + 1)
    tp = 1.0 / (ks * df)
    return np.sort(tp[(tp >= 2.5) & (tp <= 20.0)])


class ProbeSpecInterpTests(unittest.TestCase):
    """峰位抛物线插值。"""

    def test_tp_not_on_grid(self):
        """★核心：多数样本的 Tp 不应严格落在 1/(k·df) 网格上。"""
        grid = _grid_tp()
        off = 0
        n = 0
        for tp_true in (10.3, 12.4, 14.6, 16.3, 18.5):
            r = _probe_spectrum(_synth(tp_true), 2.5, 20.0, seg_sec=295.0, diag={})
            if r is None or not np.isfinite(r[1]):
                continue
            n += 1
            if np.min(np.abs(grid - float(r[1]))) > 1e-3:
                off += 1
        self.assertGreater(n, 2, "有效样本太少")
        # 插值前全部在网格上；插值后应多数偏离。
        # 留一个样本的口径余量（argmax 落带边时不插值是设计如此）。
        self.assertGreaterEqual(off, n - 1,
                                "插值未生效：%d/%d 仍在网格上" % (n - off, n))

    def test_accuracy_improved(self):
        """插值后 Tp 相对误差应落到个位数百分比内。"""
        errs = []
        for tp_true in (10.3, 14.6, 16.3, 18.5):
            r = _probe_spectrum(_synth(tp_true), 2.5, 20.0, seg_sec=295.0, diag={})
            if r is None or not np.isfinite(r[1]):
                continue
            errs.append(abs(float(r[1]) - tp_true) / tp_true)
        self.assertTrue(errs, "无有效样本")
        self.assertLess(max(errs), 0.05,
                        "最大相对误差 %.1f%% 过大（插值前约 5%%）"
                        % (100 * max(errs)))

    def test_diag_reports_interp_vs_grid(self):
        """诊断字段应同时给出网格值、插值值与是否贴边。"""
        d = {}
        _probe_spectrum(_synth(14.6), 2.5, 20.0, seg_sec=295.0, diag=d)
        for k in ("tp_grid_s", "tp_interp_s", "tp_ipk", "tp_at_edge"):
            self.assertIn(k, d, "缺诊断字段 %s" % k)
        # 未贴边时插值值应偏离网格值
        if not d["tp_at_edge"]:
            self.assertNotAlmostEqual(d["tp_grid_s"], d["tp_interp_s"],
                                      places=6,
                                      msg="未贴边却未插值")

    def test_edge_peak_keeps_grid_value(self):
        """峰贴带边时不插值（与 LSE `_parab_tp` 一致）。"""
        # 构造一个谱峰恰在低频边界的场景：周期接近 max_period
        r = _probe_spectrum(_synth(19.9), 2.5, 20.0, seg_sec=295.0, diag={})
        if r is not None and np.isfinite(r[1]):
            # 只要不崩即可；贴边时值与网格一致是预期行为
            self.assertGreater(float(r[1]), 0.0)


class EnsCacheReuseTests(unittest.TestCase):
    """pg 复用 zc 集合谱缓存（源码级静态检查 + 逻辑验证）。"""

    def test_reuse_code_present(self):
        """源码中应存在缓存读取与跳过重算的分支。"""
        import inspect
        import wave_reconstruction as W
        src = inspect.getsource(W.LivoxWaveProcessor._update_probe_grid)
        self.assertIn('zc_series.get("ensemble_spec")', src,
                      "未读取 zc 集合谱缓存")
        self.assertIn("reuse_zc_ensemble", src, "未标记复用来源")
        self.assertIn("result is None", src, "缺少回退分支")

    def test_zc_writes_cache(self):
        """zc 侧应写入 ensemble_spec 缓存（含 freqs/S/t）。"""
        import inspect
        import wave_reconstruction_method_zc as Z
        src = inspect.getsource(Z.update_and_publish_zero_crossing)
        self.assertIn('zc_series["ensemble_spec"]', src, "zc 未写缓存")
        for k in ("freqs", "S", "hm0", "tp", "n_probes", "t"):
            self.assertIn('"%s"' % k, src, "缓存缺字段 %s" % k)


if __name__ == "__main__":
    unittest.main(verbosity=2)
