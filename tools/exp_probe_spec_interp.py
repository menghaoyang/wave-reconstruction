#!/usr/bin/env python3
"""R6.29 验证：集合谱 Tp 加抛物线插值后的量化台阶改善。"""
import os
import sys

import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(_HERE),
                                "src", "chapter10_tutorials", "src"))

from wave_reconstruction_method_probe_grid import _probe_spectrum  # noqa: E402

G = 9.81


def synth_probes(tp_true, n_probes=40, dur=300.0, dt=0.5, hs=0.3, seed=1):
    """合成探针序列：主峰在 1/tp_true，带随机相位（模拟真实海况）。"""
    rng = np.random.default_rng(seed)
    t = np.arange(0.0, dur, dt)
    out = []
    for _ in range(n_probes):
        # 主成分 + 少量邻近分量，形成有限宽度的谱峰
        z = np.zeros_like(t)
        for _k in range(5):
            f = (1.0 / tp_true) * (1.0 + 0.06 * rng.normal())
            z += rng.normal(0.0, hs / 4.0 / 2.2) * np.sin(
                2 * np.pi * f * t + rng.uniform(0, 2 * np.pi))
        out.append((t.copy(), z))
    return out


def main():
    print("=" * 78)
    print("R6.29 集合谱 Tp 抛物线插值验证")
    print("=" * 78)
    print("频率网格: seg_eff=295s, dt=0.5s -> n_seg=590, df=2/590=0.003390 Hz")
    print()

    # 网格上相邻 Tp 值（无插值时的可能取值）
    fs = 2.0
    n_seg = 590
    df = fs / n_seg
    f_lo, f_hi = 1.0 / 20.0, 1.0 / 2.5
    ks = np.arange(int(np.ceil(f_lo / df)), int(np.floor(f_hi / df)) + 1)
    grid_tp = 1.0 / (ks * df)
    grid_tp = np.sort(grid_tp[(grid_tp >= 2.5) & (grid_tp <= 20.0)])

    print("无插值时可取的 Tp 值（10~20 s 段，共 %d 个点）：" % (
        np.sum((grid_tp >= 10) & (grid_tp <= 20))))
    seg = grid_tp[(grid_tp >= 10) & (grid_tp <= 20)]
    print("  " + " ".join("%.2f" % v for v in seg[:12]) + " ...")
    print("  相邻台阶: 最小 %.3f s / 最大 %.3f s" % (
        np.min(np.diff(seg)), np.max(np.diff(seg))))
    print()

    print("-" * 78)
    print("真值扫描：检查插值后 Tp 是否落在网格点**之间**（证明插值生效）")
    print("-" * 78)
    print("%-10s %10s %12s %12s %10s" % ("真值Tp", "输出Tp", "误差", "相对误差", "是否在网格上"))
    hits_grid = 0
    errs = []
    for tp_true in (10.3, 12.4, 14.6, 16.3, 18.5, 19.4):
        smp = synth_probes(tp_true)
        r = _probe_spectrum(smp, 2.5, 20.0, seg_sec=295.0, diag={})
        if r is None:
            print("%-10.2f  估计失败" % tp_true)
            continue
        tp_out = float(r[1])
        err = tp_out - tp_true
        errs.append(abs(err) / tp_true)
        # 判断是否落在网格点上（容差 1e-3）
        on_grid = bool(np.min(np.abs(grid_tp - tp_out)) < 1e-3)
        if on_grid:
            hits_grid += 1
        print("%-10.2f %10.4f %+12.4f %11.2f%% %10s"
              % (tp_true, tp_out, err, 100 * err / tp_true,
                 "是（未插值）" if on_grid else "否（已插值）"))

    print()
    if errs:
        print("平均相对误差: %.2f%%   最大: %.2f%%"
              % (100 * np.mean(errs), 100 * np.max(errs)))
        print("落在网格点上的样本: %d / %d  %s"
              % (hits_grid, len(errs),
                 "✓ 插值生效" if hits_grid < len(errs) else "✗ 全部仍在网格上"))
    print()
    print("说明：预期插值后 Tp 不再严格落在 1/(k·df) 上，误差从 ~5%% 降到 ~1%% 量级。")


if __name__ == "__main__":
    main()
