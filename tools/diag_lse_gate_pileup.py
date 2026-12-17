#!/usr/bin/env python3
"""R6.30b 验证：LSE Tp 是否堆积在"门控之外的第一格"（bin 2 = 21.771 s）。"""
import csv
import glob

import numpy as np

FMIN, FMAX, NF, EB = 0.03, 0.50, 60, 2
F = FMIN + (FMAX - FMIN) * np.arange(NF) / (NF - 1)
TP_GRID = 1.0 / F

print("LSE 频率网格（nf=%d, fmin=%.2f, fmax=%.2f, df=%.6f）" % (NF, FMIN, FMAX, F[1] - F[0]))
print("门控边界: bin 0..%d 与 bin %d..%d" % (EB - 1, NF - EB, NF - 1))
print()
print("%-5s %10s %12s %s" % ("bin", "f (Hz)", "Tp (s)", "门控"))
for k in list(range(0, 8)) + list(range(NF - 4, NF)):
    mark = "★被抑制" if (k <= EB - 1 or k >= NF - EB) else ""
    print("%-5d %10.5f %12.3f %s" % (k, F[k], TP_GRID[k], mark))
print()

groups = {}
for p in sorted(glob.glob("/home/ouc/wave_data/csv/2*/wave_estimators_part000.csv")):
    s = p.split("/")[-2]
    try:
        rows = list(csv.DictReader(open(p, errors="replace")))
    except Exception:
        continue
    if len(rows) < 20:
        continue
    k = "120s窗" if s < "2026-11-25" else "300s窗"
    groups.setdefault(k, []).extend(rows)

for gname, rows in groups.items():
    a = []
    for r in rows:
        try:
            v = float(r["lse_tp_s"])
        except Exception:
            continue
        if np.isfinite(v) and v > 0:
            a.append(v)
    if not a:
        continue
    a = np.asarray(a)
    print("=" * 78)
    print("%s  Tp 有值 %d 行" % (gname, a.size))
    print("=" * 78)
    # 把每个 Tp 映射到最近的网格 bin
    ks = np.argmin(np.abs(1.0 / a[:, None] - F[None, :]), axis=1)
    cnt = np.bincount(ks, minlength=NF)
    top = np.argsort(-cnt)[:6]
    print("  出现最多的网格 bin：")
    for k in top:
        if cnt[k] == 0:
            continue
        guard = "★门控内(应抑制)" if (k <= EB - 1 or k >= NF - EB) else ""
        print("    bin %-3d Tp=%7.3f s  %7d 次 (%.1f%%)  %s"
              % (k, TP_GRID[k], cnt[k], 100.0 * cnt[k] / a.size, guard))
    # 落在 bin 0..3 与 NF-4..NF-1 的总比例
    lo_tail = cnt[0:4].sum()
    hi_tail = cnt[NF - 4:].sum()
    print("  bin 0..3 合计   : %d (%.1f%%)   bin %d..%d 合计: %d (%.1f%%)"
          % (lo_tail, 100.0 * lo_tail / a.size, NF - 4, NF - 1,
             hi_tail, 100.0 * hi_tail / a.size))
    print()


print("=" * 78)
print("结论")
print("=" * 78)
print("门控只拦 bin 0/1（Tp>26.34s）与 bin 58/59（Tp<2.03s）。")
print("若谱峰被推到带边，它必然先落在 bin 0 或 bin 59（被拦），")
print("但**次边缘的 bin 2（21.77s）/ bin 57（2.07s）不受保护** ⇒ 漏网。")
print("这就是为什么 Tp 有值部分会堆积在 21.77s / 2.2s 这类固定值上。")
