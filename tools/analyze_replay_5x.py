#!/usr/bin/env python3
"""统计回放测试：输入帧数 vs 处理帧数（唯一仿真时间戳），以及帧间间隔。"""
import csv
import sys
import statistics

GRID = sys.argv[1] if len(sys.argv) > 1 else '/tmp/replay_81pt_5x_grid.csv'
BAG_FRAMES = int(sys.argv[2]) if len(sys.argv) > 2 else 2992

rows = list(csv.reader(open(GRID, newline='')))
data = [r for r in rows[2:] if r]

t, tot, used, fill = [], [], [], []
for r in data:
    try:
        t.append(float(r[0]))
        fill.append(float(r[7]))
        tot.append(float(r[10]))
        used.append(float(r[11]))
    except (ValueError, IndexError):
        pass

u = sorted(set(t))
d = [b - a for a, b in zip(u, u[1:])]

print('grid_records            = %d' % len(t))
print('unique_sim_timestamps   = %d' % len(u))
if u:
    print('sim_span                = %.3f s' % (u[-1] - u[0]))
if d:
    print('dt_median               = %.4f s' % statistics.median(d))
    print('dt_min / dt_max         = %.4f / %.4f s' % (min(d), max(d)))
    skew = [x for x in d if abs(x - statistics.median(d)) > 1e-3]
    print('non_median_intervals    = %d (%.1f%%)' % (len(skew), 100.0 * len(skew) / len(d)))
print('bag_input_frames        = %d' % BAG_FRAMES)
print('processed_fraction      = %.2f %%' % (100.0 * len(u) / BAG_FRAMES))
print('missing_fraction        = %.2f %%' % (100.0 * (1 - len(u) / BAG_FRAMES)))
if tot:
    print('points_per_frame median = %.0f (used %.0f)' % (statistics.median(tot), statistics.median(used)))
if fill:
    print('fill_ratio median       = %.3f  min=%.3f max=%.3f'
          % (statistics.median(fill), min(fill), max(fill)))
