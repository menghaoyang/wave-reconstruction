#!/usr/bin/env python3
"""比较两个 rostopic echo -p 导出的 CSV：忽略首列(时间)，比较其余数值列的逐行序列。

用法: python3 compare_csv_numeric.py <a.csv> <b.csv>
"""
import csv
import math
import sys

A, B = sys.argv[1], sys.argv[2]


def load(p):
    rows = list(csv.reader(open(p, newline='')))
    body = rows[2:] if len(rows) > 2 else []
    out = []
    for r in body:
        vals = []
        for x in r[1:]:
            try:
                vals.append(float(x))
            except ValueError:
                vals.append(float('nan'))
        if vals:
            out.append(vals)
    return out


a, b = load(A), load(B)
print('A=%s rows=%d' % (A, len(a)))
print('B=%s rows=%d' % (B, len(b)))


def same(x, y):
    xn, yn = math.isnan(x), math.isnan(y)
    if xn and yn:
        return True
    if xn or yn:
        return False
    return abs(x - y) <= 1e-6 * max(1.0, abs(x), abs(y))


n = min(len(a), len(b))
if n == 0:
    print('verdict = NO_DATA')
    raise SystemExit(0)

ident = 0
maxd = 0.0
diffs = []
for i in range(n):
    if len(a[i]) != len(b[i]):
        diffs.append((i, a[i], b[i]))
        continue
    if all(same(x, y) for x, y in zip(a[i], b[i])):
        ident += 1
    else:
        d = max((abs(x - y) for x, y in zip(a[i], b[i])
                 if not (math.isnan(x) or math.isnan(y))), default=float('nan'))
        if not math.isnan(d):
            maxd = max(maxd, d)
        diffs.append((i, a[i], b[i]))

print('compared=%d identical=%d (%.2f%%)' % (n, ident, 100.0 * ident / n))
print('max_abs_diff=%.6g' % maxd)
for i, x, y in diffs[:5]:
    print('  #%d A=%s' % (i, x[:6]))
    print('      B=%s' % (y[:6],))
print('verdict = %s' % ('IDENTICAL' if ident == n else 'DIFFERS'))
