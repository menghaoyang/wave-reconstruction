#!/usr/bin/env python3
"""R6.27 补充2：定位 zc 与 pg 不一致的 5% 样本特征。"""
# [历史脚本 R6.31] zc_tp_spec_s 列已于 R6.31 删除，本脚本仅适用于旧 CSV。
import csv
import glob
import math

import numpy as np

rows = []
for p in sorted(glob.glob("/home/ouc/wave_data/csv/2*/wave_estimators_part000.csv")):
    try:
        for r in csv.DictReader(open(p)):
            rows.append(r)
    except Exception:
        continue


def col(name):
    out = []
    for r in rows:
        try:
            out.append(float(r[name]))
        except Exception:
            out.append(float("nan"))
    return np.asarray(out, dtype=float)


zc = col("zc_tp_spec_s")
pg = col("pg_tp_spec_s")
hs = col("hs_ts_4sigma_m")
nw = col("zc_n_waves")
vpr = col("zc_valid_probes")
npu = col("pg_n_probes_used")

both = np.isfinite(zc) & np.isfinite(pg) & (zc > 0) & (pg > 0)
d = np.where(both, np.abs(zc - pg), np.nan)
diff = both & (d > 0.01)
same = both & (d <= 1e-9)

print("两者都有值 : %d" % both.sum())
print("完全相等   : %d (%.1f%%)" % (same.sum(), 100 * same.sum() / both.sum()))
print("有差异     : %d (%.1f%%)" % (diff.sum(), 100 * diff.sum() / both.sum()))


def show(name, m):
    print("\n【%s】n=%d" % (name, m.sum()))
    for label, arr in (("zc_tp", zc), ("pg_tp", pg), ("Hs", hs),
                       ("n_waves", nw), ("valid_probes", vpr),
                       ("pg_probes_used", npu)):
        g = arr[m]
        g = g[np.isfinite(g)]
        if g.size == 0:
            print("  %-16s 全 NaN" % label)
            continue
        print("  %-16s 中位=%9.3f  p10=%9.3f  p90=%9.3f"
              % (label, np.median(g), np.percentile(g, 10), np.percentile(g, 90)))


show("有差异样本", diff)
show("完全相等样本", same)

# 差异样本里 zc 比 pg 长还是短？
if diff.sum() > 10:
    d2 = zc[diff] - pg[diff]
    print("\n差异方向: zc 比 pg 长 %.1f%% 的样本, 短 %.1f%%"
          % (100 * np.mean(d2 > 0), 100 * np.mean(d2 < 0)))
    print("差值中位=%+.3f s  |差|中位=%.3f s  最大=%.3f s"
          % (np.median(d2), np.median(np.abs(d2)), np.max(np.abs(d2))))
    # 谁更可能对？看哪一方的 Tm 与 Tp 关系更自洽（Tp/Tm01 > 1）
    print("\n提示：Tp/Tm01 应 > 1（谱峰周期大于平均周期）。用 CSV 的 lse_tm01 作参照不合"
          "适（不同方法），改用 zc_tm_zc_s 与 pg_tm_zc_s 各自配对比值：")
    ztm = col("zc_tm_zc_s")
    ptm = col("pg_tm_zc_s")
    m1 = diff & np.isfinite(ztm) & (ztm > 0)
    if m1.sum() > 10:
        r1 = zc[m1] / ztm[m1]
        print("  zc: Tp/Tm 中位=%.3f  <1 的比例=%.1f%%"
              % (np.median(r1), 100 * np.mean(r1 < 1)))
    m2 = diff & np.isfinite(ptm) & (ptm > 0)
    if m2.sum() > 10:
        r2 = pg[m2] / ptm[m2]
        print("  pg: Tp/Tm 中位=%.3f  <1 的比例=%.1f%%"
              % (np.median(r2), 100 * np.mean(r2 < 1)))
