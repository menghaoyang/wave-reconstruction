#!/usr/bin/env python3
"""从 R5.7 在线实验 launch 日志中提取 L1_msg / L5_fft / inflight_lost 的最终值。

按 <frame_rate> 聚合，比较在线 5Hz / 10Hz 配置下的处理率。
用法: python3 compare_online_rates.py /tmp/r57_*_launch.log
"""
import glob
import re
import sys
from collections import defaultdict

pats = sys.argv[1:] or sorted(glob.glob('/tmp/r57_*_launch.log'))

l1_re = re.compile(r'L1_msg:n=(\d+)')
l5_re = re.compile(r'L5_fft:n=(\d+)')
fid_re = re.compile(r'\[FIDTRACE\] inflight_lost=(\d+) deq=(\d+)')

rows = []
for p in pats:
    l1 = l5 = None
    lost = deq = None
    n_layer = 0
    for line in open(p, errors='ignore'):
        if '[LAYER]' in line:
            n_layer += 1
            m1 = l1_re.search(line)
            m5 = l5_re.search(line)
            if m1:
                l1 = int(m1.group(1))
            if m5:
                l5 = int(m5.group(1))
        m = fid_re.search(line)
        if m:
            lost = int(m.group(1))
            deq = int(m.group(2))
    name = p.rsplit('/', 1)[-1]
    fr = re.search(r'_f(\d+)_', name)
    fr = int(fr.group(1)) if fr else -1
    rows.append((fr, name, l1, l5, lost, deq, n_layer))

print('%-4s %-46s %8s %8s %8s %8s %6s' % ('rate', 'log', 'L1', 'L5', 'rat%', 'lost', 'layers'))
for fr, name, l1, l5, lost, deq, n_layer in sorted(rows):
    ratio = (100.0 * l5 / l1) if l1 else float('nan')
    print('%-4s %-46s %8s %8s %8.1f %8s %6d'
          % ('%dHz' % fr, name.replace('r57_20261103_114901_', ''), l1, l5, ratio, lost, n_layer))

agg = defaultdict(list)
for fr, name, l1, l5, lost, deq, n_layer in rows:
    if l1:
        agg[fr].append(100.0 * l5 / l1)
print()
for fr in sorted(agg):
    v = agg[fr]
    print('%dHz  n=%d  processed_mean=%.1f%%  min=%.1f  max=%.1f'
          % (fr, len(v), sum(v) / len(v), min(v), max(v)))
