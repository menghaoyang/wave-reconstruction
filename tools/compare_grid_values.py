#!/usr/bin/env python3
"""逐帧比较两次回放采集到的 /wave/grid_stats 数值序列，判定倍速是否改变结果。

用法: python3 compare_grid_values.py <a.jsonl> <b.jsonl>
"""
import json
import sys

A = sys.argv[1]
B = sys.argv[2]


def load(p):
    recs = []
    with open(p) as f:
        for line in f:
            line = line.strip()
            if line:
                recs.append(json.loads(line)['data'])
    return recs


a = load(A)
b = load(B)
print('A=%s  frames=%d' % (A, len(a)))
print('B=%s  frames=%d' % (B, len(b)))
print('same_length = %s' % (len(a) == len(b)))

n = min(len(a), len(b))
identical = 0
diffs = []
for i in range(n):
    x, y = a[i], b[i]
    if len(x) != len(y):
        diffs.append((i, 'len', len(x), len(y)))
        continue
    if x == y:
        identical += 1
    else:
        md = max(abs(p - q) for p, q in zip(x, y))
        diffs.append((i, 'val', md, len(x)))

print('compared      = %d' % n)
print('identical     = %d (%.2f%%)' % (identical, 100.0 * identical / max(n, 1)))
print('mismatched    = %d' % len(diffs))
for d in diffs[:10]:
    print('  first diff: frame=%d kind=%s a=%s b=%s' % d)

if diffs:
    vals = [d[2] for d in diffs if d[1] == 'val']
    if vals:
        print('max_abs_diff  = %.6g' % max(vals))
    print('verdict = NOT_IDENTICAL')
else:
    print('verdict = IDENTICAL')
