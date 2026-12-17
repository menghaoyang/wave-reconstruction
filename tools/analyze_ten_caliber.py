#!/usr/bin/env python3
"""实机十口径精度快照（读 wave_estimators_part*.csv）。

用法
----
    python3 tools/analyze_ten_caliber.py                    # 最新会话整个文件
    python3 tools/analyze_ten_caliber.py <session_dir_or_csv>
    python3 tools/analyze_ten_caliber.py <csv> --last 3600  # 只看最后 1 小时

注意（列名陷阱）
----------------
- `hs_ts_sigma_m` 是 **σ 本身**（4σ = 4×它），时域 SIG 在 `hs_tdsig_m`。
- `zc_hm0_spec_m` 在 `zc_hm0_enable=false` 时恒为 NaN（R6.15 起默认打开）。
- ZC 波高有两个：`hs_h13_m`（零上跨逐波 H1/3，带限 2.5~20 s）与
  `zc_hm0_spec_m`（同一批探针的谱 Hm0，同带限）。

浪向统计必须用**圆周统计**
--------------------------
三个浪向口径的取值都在模 180°（梯度法）或模 360°（探针阵/谱峰向）的圆周上。
直接取算术中位数/标准差会在 ±180° 处出现假跳变，把一致性其实很好的解算成
167% 的"变异"（实测 `probe_dir_deg` 就是这样：线性 CV=167%，但
corr_x=0.66 / corr_y=0.93，互相关峰很尖，说明时滞解得很好）。故这里改用：
  合向量长度 R = |mean(e^{i·k·θ})|（k=1 用 360°，k=2 用 180°）
  圆周均值 θ̄ = arg(mean(e^{i·k·θ}))/k
R∈[0,1] 直接就是"一致性"，R→0 说明样本在圆周上均匀散布 ⇒ 该口径不可信。
"""
import argparse
import glob
import math
import os
import sys

import numpy as np

HS_KEYS = [
    ("hs_ts_4sigma_m", "时域4σ"),
    ("hs_tdsig_m", "时域SIG"),
    ("hs_h13_m", "上跨零点H1/3"),
    ("zc_hm0_spec_m", "上跨零点Hm0"),
    ("pg_hm0_m", "探针谱Hm0"),
    ("lse_hm0_m", "LSE Hm0"),
]
TP_KEYS = [
    ("zc_tm_zc_s", "ZC平均Tm"),
    ("pg_tp_spec_s", "探针谱Tp"),
    ("lse_tp_s", "LSE Tp"),
    ("lse_tm01_s", "LSE Tm01"),
]
# (列, 名称, 周期 k)：k=1 表示 360° 圆周，k=2 表示模 180°
# LSE 谱峰向在代码里做了 `th_hat %= 180`，梯度结构张量本身就是张量主方向（模 180），
# 只有探针阵向来自 atan2(τy/Δy, τx/Δx)，是完整 360°。用错周期会把一致解算成散布。
DIR_KEYS = [
    ("lse_dir_deg", "LSE谱峰向(模180)", 2),
    ("probe_dir_deg", "探针阵向(360)", 1),
    ("grad_dir_deg", "梯度向(模180)", 2),
]


def _load(path):
    raw = np.genfromtxt(path, delimiter=",", names=True, dtype=float,
                        invalid_raise=False)
    if raw.dtype.names is None:
        raise SystemExit("no header: %s" % path)
    return raw


def _stats(x):
    x = np.asarray(x, dtype=float)
    x = x[np.isfinite(x)]
    if x.size == 0:
        return None
    return {
        "n": x.size,
        "med": float(np.median(x)),
        "p5": float(np.percentile(x, 5)),
        "p95": float(np.percentile(x, 95)),
        "std": float(np.std(x)),
        "cv": (float(100.0 * np.std(x) / np.mean(x))
               if abs(np.mean(x)) > 1e-12 else float("nan")),
    }


def _circ_stats(x, k=1):
    """圆周统计：返回 (圆周均值_deg, 合向量长度 R, n)。R 越接近 1 越一致。"""
    x = np.asarray(x, dtype=float)
    x = x[np.isfinite(x)]
    if x.size == 0:
        return None
    ang = np.deg2rad(k * x)
    c = float(np.mean(np.cos(ang)))
    s = float(np.mean(np.sin(ang)))
    R = math.hypot(c, s)
    mean = math.degrees(math.atan2(s, c)) / k
    period = 360.0 / k
    return mean % period, R, x.size


def _line(name, s, ref=None):
    if s is None:
        return "%-14s %8s" % (name, "—")
    rel = ""
    if ref is not None and abs(ref) > 1e-12:
        rel = "%+7.2f%%" % (100.0 * (s["med"] - ref) / ref)
    return "%-14s %8.4f %9s %7.1f  %7.4f~%7.4f  n=%d" % (
        name, s["med"], rel, s["cv"], s["p5"], s["p95"], s["n"])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("path", nargs="?", default="")
    ap.add_argument("--last", type=float, default=0.0,
                    help="只看最后 N 秒（按 t_sec 跨度）")
    ap.add_argument("--ref", default="hs_ts_4sigma_m",
                    help="相对误差参考列，默认 hs_ts_4sigma_m")
    args = ap.parse_args()

    path = args.path
    if not path:
        cands = sorted(glob.glob("/home/ouc/wave_data/*/"), key=os.path.getmtime)
        if not cands:
            raise SystemExit("no session dirs")
        path = cands[-1]
    if os.path.isdir(path):
        parts = sorted(glob.glob(os.path.join(path, "wave_estimators_part*.csv")))
        if not parts:
            raise SystemExit("no csv in %s" % path)
        path = max(parts, key=os.path.getmtime)
    if not os.path.isfile(path):
        raise SystemExit("not found: %s" % path)

    d = _load(path)
    names = d.dtype.names or ()
    t = np.asarray(d["t_sec"], dtype=float)
    if args.last > 0.0:
        m = t >= (np.nanmax(t) - args.last)
    else:
        m = np.ones(t.shape, dtype=bool)

    print("file   : %s" % path)
    print("rows   : %d (used %d)" % (t.size, int(m.sum())))
    if t.size > 1:
        print("span   : %.1f s  (%.2f -> %.2f)" % (
            np.nanmax(t) - np.nanmin(t), np.nanmin(t), np.nanmax(t)))
    if "fresh_count" in names:
        fc = np.asarray(d["fresh_count"], dtype=float)[m]
        fc = fc[np.isfinite(fc)]
        if fc.size:
            print("fresh  : med=%.0f  min=%.0f  (0 表示数据不新鲜)" % (
                np.median(fc), fc.min()))
    print()

    ref = _stats(np.asarray(d[args.ref], dtype=float)[m]) if args.ref in names else None
    ref_med = ref["med"] if ref else None

    print("波高口径       中位      相对4σ     变异%    P5~P95")
    print("-" * 72)
    for key, label in HS_KEYS:
        if key not in names:
            continue
        print(_line(label, _stats(np.asarray(d[key], dtype=float)[m]), ref_med))

    print()
    print("周期口径       中位        变异%     P5~P95")
    print("-" * 72)
    for key, label in TP_KEYS:
        if key not in names:
            continue
        print(_line(label, _stats(np.asarray(d[key], dtype=float)[m])))

    print()
    print("浪向口径（圆周统计）   圆周均值   R(一致性)   P5~P95        n")
    print("-" * 72)
    for key, label, k in DIR_KEYS:
        if key not in names:
            continue
        x = np.asarray(d[key], dtype=float)[m]
        cs = _circ_stats(x, k)
        if cs is None:
            print("%-16s %8s" % (label, "—"))
            continue
        mean, R, n = cs
        s = _stats(x)
        print("%-16s %8.2f %10.3f   %7.2f~%7.2f  n=%d" % (
            label, mean, R, s["p5"], s["p95"], n))
    print()
    print("R 解读：→1 表示各时刻解高度一致；<0.3 表示在圆周上近乎均匀散布，"
          "该口径当前不可用。")


if __name__ == "__main__":
    sys.exit(main())
