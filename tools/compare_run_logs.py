#!/usr/bin/env python3
"""比较两次运行的 launch 日志：提取算法输出行（去掉时间戳）后逐条比对。

用法: python3 compare_run_logs.py <a.log> <b.log>
"""
import re
import sys

A, B = sys.argv[1], sys.argv[2]
TS = re.compile(r'^\[[A-Z]+\]\s+\[[0-9.]+,?\s*[0-9.]*\]:\s*')
KEYS = ('[wave]', '[probe_grid]', '[r32diag]', '[PROBESPEC]', '[perf]', '[FIDTRACE]')


def extract(path):
    out = []
    for line in open(path, errors='ignore'):
        line = line.rstrip('\n')
        if not any(k in line for k in KEYS):
            continue
        msg = TS.sub('', line)
        msg = re.sub(r'\s+', ' ', msg).strip()
        out.append(msg)
    return out


a, b = extract(A), extract(B)
print('A=%s lines=%d' % (A, len(a)))
print('B=%s lines=%d' % (B, len(b)))

n = min(len(a), len(b))
same = 0
first_diff = None
for i in range(n):
    if a[i] == b[i]:
        same += 1
    elif first_diff is None:
        first_diff = i

print('compared=%d identical=%d (%.1f%%)' % (n, same, 100.0 * same / max(n, 1)))
if first_diff is not None:
    print('first diff at #%d' % first_diff)
    print('  A: %s' % a[first_diff][:300])
    print('  B: %s' % b[first_diff][:300])

# 只比较 ZC 波高数值（允许个别行因节流时机不同而错位）
zc = re.compile(r'ZC Hs=([0-9.]+) m Tp=([0-9.]+) s')
za = [m.groups() for m in (zc.search(x) for x in a) if m]
zb = [m.groups() for m in (zc.search(x) for x in b) if m]
print()
print('ZC samples A=%d B=%d' % (len(za), len(zb)))
k = min(len(za), len(zb))
if k:
    diffs = [(i, za[i], zb[i]) for i in range(k) if za[i] != zb[i]]
    print('ZC identical=%d/%d' % (k - len(diffs), k))
    for d in diffs[:5]:
        print('  #%d A=%s B=%s' % d)
print('verdict = %s' % ('IDENTICAL' if same == n and not (za and zb and len(diffs)) else 'DIFFERS'))
