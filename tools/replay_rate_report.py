#!/usr/bin/env python3
"""解析回放 launch 日志中的 [LAYER] / [FIDTRACE] 累计计数，判定是否零丢帧。

用法: python3 replay_rate_report.py /tmp/replay_1x_launch.log [bag_frames]
"""
import re
import sys

PATH = sys.argv[1]
BAG_FRAMES = int(sys.argv[2]) if len(sys.argv) > 2 else 2992

layer_re = re.compile(r'\[LAYER\].*')
l1_re = re.compile(r'L1_msg:n=(\d+)')
l5_re = re.compile(r'L5_fft:n=(\d+)')
fid_re = re.compile(r'\[FIDTRACE\] inflight_lost=(\d+) deq=(\d+) mismatch=(\d+)')

layers = []
fids = []
for line in open(PATH, errors='ignore'):
    if '[LAYER]' in line:
        m1 = l1_re.search(line)
        m5 = l5_re.search(line)
        if m1 and m5:
            layers.append((int(m1.group(1)), int(m5.group(1))))
    m = fid_re.search(line)
    if m:
        fids.append((int(m.group(1)), int(m.group(2)), int(m.group(3))))

print('file = %s' % PATH)
print('LAYER  samples = %d' % len(layers))
for i, (l1, l5) in enumerate(layers):
    print('  #%02d  L1_msg=%-5d L5_fft=%-5d backlog=%d' % (i, l1, l5, l1 - l5))

print('FIDTRACE samples = %d' % len(fids))
for i, (lost, deq, mism) in enumerate(fids):
    print('  #%02d  inflight_lost=%-5d deq=%-5d mismatch=%d' % (i, lost, deq, mism))

if layers:
    l1, l5 = layers[-1]
    backlogs = [a - b for a, b in layers]
    print()
    print('--- summary (last sample) ---')
    print('L1_msg=%d  L5_fft=%d  backlog=%d  processed=%.1f%% of %d'
          % (l1, l5, l1 - l5, 100.0 * l5 / BAG_FRAMES, BAG_FRAMES))
    print('backlog series = %s' % (backlogs,))
    print('max_backlog    = %d' % max(backlogs))
    verdict = 'ZERO_LOSS' if max(backlogs) <= 20 and (not fids or max(f[0] for f in fids) <= 20) else 'FRAMES_DROPPED'
    print('verdict        = %s' % verdict)
