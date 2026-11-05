#!/usr/bin/env python3
"""分析 grid_stats 事件流：区分重复/唯一仿真时间戳，评估回放处理率。"""
import json
import statistics
import sys

PATH = sys.argv[1] if len(sys.argv) > 1 else '/tmp/grid_stats_5x.jsonl'
BAG_FRAMES = int(sys.argv[2]) if len(sys.argv) > 2 else 2992

recs = []
with open(PATH) as f:
    for line in f:
        line = line.strip()
        if line:
            recs.append(json.loads(line))

stamps = [r['stamp_ns'] for r in recs]
uniq = sorted(set(stamps))
d = [b - a for a, b in zip(uniq, uniq[1:])]

print('messages_received       = %d' % len(recs))
print('unique_stamps           = %d' % len(uniq))
print('duplicate_stamps        = %d' % (len(recs) - len(uniq)))
if uniq:
    print('sim_span                = %.3f s' % ((uniq[-1] - uniq[0]) / 1e9))
if d:
    med = statistics.median(d) / 1e9
    print('dt_median               = %.4f s' % med)
    print('dt_min / dt_max         = %.4f / %.4f s' % (min(d) / 1e9, max(d) / 1e9))
    off = [x for x in d if abs(x / 1e9 - med) > 0.02 * med]
    print('intervals_off_median    = %d / %d (%.1f%%)' % (len(off), len(d), 100.0 * len(off) / len(d)))
print('bag_input_frames        = %d' % BAG_FRAMES)
print('processed_unique        = %.2f %%' % (100.0 * len(uniq) / BAG_FRAMES))
print('lost_fraction           = %.2f %%' % (100.0 * (1 - len(uniq) / BAG_FRAMES)))
print('processed_per_wallsec   = %.1f  (expected %.1f at 5x)' % (
    len(uniq) / 59.7 if uniq else 0, BAG_FRAMES / 59.8))
if recs:
    nd = sorted({r['n_data'] for r in recs})
    print('n_data set              = %s' % (nd[:6],))
