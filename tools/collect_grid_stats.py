#!/usr/bin/env python3
"""精确采集 /wave/grid_stats：记录接收时刻的 ROS 时间与 points 字段。

用法: python3 collect_grid_stats.py <输出文件> [超时秒]

注意：/wave/grid_stats 是 std_msgs/Float32MultiArray，**没有 header**，
因此时间戳只能取接收时的 rospy.get_rostime()。要得到仿真时间，本节点
必须在 /use_sim_time=true 且 /clock 已发布之后再启动。
"""
import json
import sys
import time

import rospy
from std_msgs.msg import Float32MultiArray

OUT = sys.argv[1] if len(sys.argv) > 1 else '/tmp/grid_stats_events.jsonl'
TIMEOUT = float(sys.argv[2]) if len(sys.argv) > 2 else 200.0

f = open(OUT, 'w')
n = 0


def cb(msg):
    global n
    n += 1
    rec = {
        'seq': n,
        'stamp_ns': rospy.get_rostime().to_nsec(),
        'n_data': len(msg.data),
        'data': list(msg.data[:4]),
    }
    f.write(json.dumps(rec) + '\n')


rospy.init_node('grid_stats_collector', anonymous=True, disable_signals=True)
rospy.Subscriber('/wave/grid_stats', Float32MultiArray, cb, queue_size=5000)
rospy.loginfo('collector ready -> %s', OUT)

t0 = time.time()
while not rospy.is_shutdown() and time.time() - t0 < TIMEOUT:
    time.sleep(0.2)
f.flush()
f.close()
print('collected=%d file=%s' % (n, OUT))
