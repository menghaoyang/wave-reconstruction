#!/usr/bin/env python3
"""比较两次回放的 /wave/params_zc CSV 数值序列。

用法: python3 compare_pzc_csv.py <a.csv> <b.csv>
params_zc 数据列: [Hs_h13_m, Tp_spec_s, Hm0_spec_m, n_waves, valid_probes]
"""
import csv
import math
import sys

A, B = sys.argv[1], sys.argv[2]


def load(p):
    rows = list(csv.reader(open(p, newline='')))
    out = []
    for r in rows[2:]:
        if len(r) < 7:
            continue
        vals = []
        for x in r[-5:]:
            try:
                vals.append(float(x))
            except ValueError:
                vals.append(float('nan'))
        out.append(vals)
    return out


a, b = load(A), load(B)
print('A=%s n=%d' % (A, len(a)))
print('B=%s n=%d' % (B, len(b)))


def same(x, y):
    if math.isnan(x) and math.isnan(y):
        return True
    if math.isnan(x) or math.isnan(y):
        return False
    return abs(x - y) <= 1e-6 * max(1.0, abs(x), abs(y))


n = min(len(a), len(b))
ident = 0
maxd = 0.0
diffs = []
for i in range(n):
    ok = all(same(x, y) for x, y in zip(a[i], b[i]))
    if ok:
        ident += 1
    else:
        d = max((abs(x - y) for x, y in zip(a[i], b[i])
                 if not (math.isnan(x) or math.isnan(y))), default=float('nan'))
        if not math.isnan(d):
            maxd = max(maxd, d)
        diffs.append((i, a[i], b[i]))

print('compared=%d identical=%d (%.1f%%)' % (n, ident, 100.0 * ident / max(n, 1)))
print('max_abs_diff=%.6g' % maxd)
for i, x, y in diffs[:5]:
    print('  #%d A=%s B=%s' % (i, x, y))
print('verdict = %s' % ('IDENTICAL' if ident == n and n > 0 else 'DIFFERS'))
