#!/usr/bin/env python3
"""R6.23 LSE Hm0 误差归因与修法实验（现场真数据）。

靶子：现场 session CSV 里 lse_hm0_m / hs_ts_4sigma_m 的中位比值（当前 −26%）。
做法：从现场 bag 的 /livox/lidar_clean 取同一 300 s 窗，按现场口径（每帧 79 点、
2 Hz 抽帧）重建 LSE 输入，逐一改变：

  A. point_noise_remove  on / off          —— 验证「过扣」
  B. static_remove_cell_m 1.0 / 2.0 / 3.0  —— 验证分格尺度
  C. 新增「(格,帧) 内先平均，再算时间方差」—— R6.20 提出的正确修法

用法：
    python3 tools/exp_lse_hm0_field.py            # 全部
    python3 tools/exp_lse_hm0_field.py csv        # 只看 CSV 靶子
    python3 tools/exp_lse_hm0_field.py bag        # 只跑 bag 实验
"""
import csv
import glob
import math
import os
import sys

import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(_HERE),
                                "src", "chapter10_tutorials", "src"))

import wave_reconstruction_method_lse_spec as L  # noqa: E402

BAG = "/home/ouc/wave_data/2026-11-23_153544/wave_reconstruction_lidar_0.bag"
CSV = "/home/ouc/wave_data/2026-11-23_153544/wave_estimators_part000.csv"
PTS_PER_FRAME = 79          # 现场生效值（rows_budget = 50000/628）
DECIM_SEC = 0.5             # 2 Hz（_lse_decim_sec）
WIN_SEC = 300.0


# ─────────────────────── ① CSV 靶子 ───────────────────────
def cmd_csv():
    print("=" * 76)
    print("① 现场 CSV 靶子：LSE Hm0 / 时域 4σ")
    print("=" * 76)
    rows = list(csv.DictReader(open(CSV)))

    def col(n):
        v = []
        for r in rows:
            try:
                v.append(float(r[n]))
            except Exception:
                v.append(float("nan"))
        return np.array(v)

    a = col("lse_hm0_m")
    b = col("hs_ts_4sigma_m")
    m = np.isfinite(a) & np.isfinite(b) & (b > 0)
    print("  配对样本 n=%d" % m.sum())
    if m.sum() == 0:
        return
    ratio = a[m] / b[m]
    print("  LSE/4σ  中位=%.4f  p10=%.4f  p90=%.4f  ⇒ 中位误差 %+.1f%%"
          % (np.median(ratio), np.percentile(ratio, 10),
             np.percentile(ratio, 90), 100 * (np.median(ratio) - 1)))
    print("  LSE Hm0  中位=%.4f   4σ 中位=%.4f"
          % (np.median(a[m]), np.median(b[m])))
    for n in ("hs_ts_4sigma_m", "hs_tdsig_m", "zc_hm0_spec_m", "pg_hm0_m",
              "lse_hm0_m", "lse_tp_s", "pg_tp_spec_s", "lse_tm01_s"):
        v = col(n)
        g = v[np.isfinite(v)]
        if g.size:
            print("  %-18s n=%4d  中位=%.4f" % (n, g.size, np.median(g)))


# ─────────────────── ② 从 bag 重建 LSE 输入 ───────────────────
def load_frames(bag_path, win_sec=WIN_SEC, npts=PTS_PER_FRAME,
                decim_sec=DECIM_SEC):
    """取 bag 末尾 win_sec 秒，按 decim_sec 抽帧、每帧均匀抽 npts 点。"""
    import rosbag
    from sensor_msgs import point_cloud2 as pc2
    from rospy import Time as rospy_Time

    b = rosbag.Bag(bag_path)
    t_lo = b.get_end_time() - win_sec
    start = rospy_Time.from_sec(float(t_lo))
    frames = []
    last_keep = None
    for _, msg, t in b.read_messages(topics=["/livox/lidar_clean"],
                                     start_time=start):
        hs = msg.header.stamp.to_sec()
        ts = hs if hs > 0 else t.to_sec()
        if last_keep is not None and (ts - last_keep) < decim_sec:
            continue
        arr = np.array([[p[0], p[1], p[2]] for p in
                        pc2.read_points(msg, field_names=("x", "y", "z"),
                                        skip_nans=True)], dtype=np.float64)
        if arr.shape[0] < max(8, npts // 4):
            continue
        last_keep = ts
        if arr.shape[0] > npts:
            k = np.linspace(0, arr.shape[0] - 1, npts).astype(np.int64)
            arr = arr[k]
        blk = np.empty((arr.shape[0], 4))
        blk[:, 0] = ts
        blk[:, 1:] = arr
        frames.append(blk)
    b.close()
    if not frames:
        return None
    smp = np.vstack(frames)
    return smp


# ───────── ③ 「(格,帧) 内先平均」的 m0 原型（不动 Stage-B） ─────────
def cell_frame_variance(t, x, y, z, cell_m):
    """按 (x,y) 分格，**先在 (格, 帧) 内求均值**，再算跨帧时间方差。

    与 `_remove_static_surface` 的唯一区别就在这里：后者直接用原始单点样本
    算时间方差，每个样本都带着完整单点测距噪声 σ_n；本函数先用格内多点平均
    把噪声压到 σ_n/√k，再算方差，因此 m0 的偏差大幅下降。

    返回 (m0, 诊断)。
    """
    t = np.asarray(t, dtype=np.float64)
    ix = np.floor(np.asarray(x) / cell_m).astype(np.int64)
    iy = np.floor(np.asarray(y) / cell_m).astype(np.int64)
    # 帧标识：时间戳（同一帧内时间戳相同）
    uniq_t, frame_id = np.unique(np.round(t, 6), return_inverse=True)
    key = (frame_id.astype(np.int64) * 100003 +
           ix * 1009 + iy).astype(np.int64)
    ukey, inv = np.unique(key, return_inverse=True)
    n_k = ukey.size
    cnt = np.bincount(inv, minlength=n_k).astype(np.float64)
    zsum = np.bincount(inv, weights=np.asarray(z, dtype=np.float64),
                       minlength=n_k)
    zc = zsum / np.maximum(cnt, 1.0)              # (格,帧) 均值
    # 把 (格,帧) 归到「格」上，跨帧求时间方差
    cell_key = np.empty(n_k, dtype=np.int64)
    cell_key[:] = (inv.size and 0)
    # 反推每组的格号：用 key 的除余
    cell_key = (ukey % 100003) // 1009
    order = np.argsort(cell_key, kind="mergesort")
    ck = cell_key[order]
    zv = zc[order]
    bounds = np.flatnonzero(np.diff(ck)) + 1
    groups = np.split(zv, bounds)
    vars_ = np.array([float(np.var(g, ddof=1)) if g.size >= 6 else np.nan
                      for g in groups], dtype=float)
    ok = vars_[np.isfinite(vars_)]
    info = {"n_cells": int(len(groups)), "n_ok": int(ok.size),
            "pts_per_cell_frame": float(cnt.mean()),
            "n_cell_frame": int(n_k)}
    if ok.size == 0:
        return float("nan"), info
    return float(np.median(ok)), info


def run_lse(smp, **kw):
    L._DIR_CACHE["t"] = -1e18
    L._DIR_CACHE["dir_deg"] = None
    L._SIGMA_CACHE["t"] = -1e18
    L._SIGMA_CACHE["sigma"] = None
    base = dict(window_sec=WIN_SEC, dir_cache_enable=True,
                static_remove_cell_m=1.0, nf_max=60, sigma_enable=False)
    base.update(kw)
    return L.estimate_lse_spectrum(smp, **base)


def cmd_bag():
    print()
    print("=" * 76)
    print("② 现场 bag 离线复现 + 修法实验（末尾 %.0f s）" % WIN_SEC)
    print("=" * 76)
    if not os.path.exists(BAG):
        print("  ✗ bag 不存在：%s" % BAG)
        return
    print("  读取 %s ..." % os.path.basename(BAG))
    smp = load_frames(BAG)
    if smp is None or smp.shape[0] < 2000:
        print("  ✗ 帧不足")
        return
    t = smp[:, 0]
    x, y, z = smp[:, 1], smp[:, 2], smp[:, 3]
    n_frames = int(np.unique(np.round(t, 6)).size)
    print("  → %d 行 / %d 帧 / %.0f s / 每帧 %.0f 点"
          % (smp.shape[0], n_frames, t[-1] - t[0], smp.shape[0] / n_frames))
    print("  z: std=%.4f m  去均值 RMS=%.4f m"
          % (z.std(), np.sqrt(np.mean((z - z.mean()) ** 2))))

    print("\n  A. point_noise_remove 开关（其余同现场）")
    print("  %-34s %8s %8s %8s %8s" % ("配置", "Hm0", "vs4σ", "Tp", "dir"))
    ref = None
    for pr in (True, False):
        o = run_lse(smp, point_noise_remove=pr)
        hm0 = o.get("hm0_m", float("nan"))
        nr = float(o.get("static", {}).get("noise_ratio", float("nan")))
        if pr:
            ref = hm0
        print("  %-34s %8.4f %8s %8.2f %8.1f   noise_ratio=%.3f"
              % ("noise_remove=%s（现场值）" % pr, hm0,
                 "" if ref is None else "%.1f%%" % (100 * (hm0 / ref - 1)),
                 o.get("tp_s", float("nan")), o.get("dir_deg", float("nan")),
                 nr))

    print("\n  B. static_remove_cell_m 尺度（noise_remove=False）")
    print("  %-34s %8s %8s %8s" % ("cell_m", "Hm0", "m0", "pts/格帧"))
    for cm in (1.0, 2.0, 3.0, 5.0):
        o = run_lse(smp, point_noise_remove=False, static_remove_cell_m=cm)
        print("  %-34s %8.4f %8.5f %8.2f"
              % ("cell=%.1f m" % cm, o.get("hm0_m", float("nan")),
                 o.get("m0_used", float("nan")),
                 o.get("static", {}).get("n_valid_cells", 0) and
                 smp.shape[0] / max(o["static"].get("n_valid_cells", 1), 1)))

    print("\n  C. 「(格,帧) 内先平均 → 时间方差」原型（只看 m0，不动 Stage-B）")
    print("  %-20s %10s %10s %12s %12s"
          % ("cell_m", "m0_原型", "Hm0_原型", "pts/格帧", "格数"))
    for cm in (1.0, 2.0, 3.0):
        m0, info = cell_frame_variance(t, x, y, z, cm)
        print("  %-20s %10.5f %10.4f %12.2f %12d"
              % ("%.1f m" % cm, m0, 4.0 * math.sqrt(max(m0, 0.0)),
                 info["pts_per_cell_frame"], info["n_cells"]))

    print("\n  D. 现有 m0（_remove_static_surface）对照")
    for cm in (1.0, 2.0, 3.0):
        o = run_lse(smp, point_noise_remove=False, static_remove_cell_m=cm)
        print("  %-20s %10.5f %10.4f"
              % ("%.1f m" % cm, o.get("m0_used", float("nan")),
                 o.get("hm0_m", float("nan"))))


if __name__ == "__main__":
    what = sys.argv[1] if len(sys.argv) > 1 else "all"
    if what in ("all", "csv"):
        cmd_csv()
    if what in ("all", "bag"):
        cmd_bag()
