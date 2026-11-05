#!/usr/bin/env python3
"""从大 bag 中截取开头 N 秒到新 bag（读到超时立即 break，不扫全文件）。

用法: python3 extract_bag_segment.py <src.bag> <dst.bag> <seconds> [start_offset_s]
"""
import sys

import rosbag

src, dst = sys.argv[1], sys.argv[2]
dur = float(sys.argv[3])
offset = float(sys.argv[4]) if len(sys.argv) > 4 else 0.0

with rosbag.Bag(src, 'r') as bi:
    t0 = float(bi.get_start_time())
    n = 0
    topics = {}
    with rosbag.Bag(dst, 'w') as bo:
        for topic, msg, t in bi.read_messages():
            el = t.to_sec() - t0
            if el < offset:
                continue
            if el > offset + dur:
                break
            bo.write(topic, msg, t)
            n += 1
            topics[topic] = topics.get(topic, 0) + 1
    print('written=%d' % n)
    for k in sorted(topics):
        print('  %-34s %d' % (k, topics[k]))
