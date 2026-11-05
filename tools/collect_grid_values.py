#!/usr/bin/env python3
"""记录指定 Float32MultiArray 话题的数值序列（不含时间戳），用于 1× vs N× 逐帧等价对比。

用法: python3 collect_grid_values.py <out.jsonl> [timeout_s] [topic]
默认 topic=/wave/grid_stats；建议改用 /wave/zc_probe_diagnostics（始终发布）。
注意：本脚本只记录 data，可在 /use_sim_time=false 下运行，不受 /clock 影响。
"""
import json
import sys
import time

import rospy
from std_msgs.msg import Float32MultiArray

OUT = sys.argv[1] if len(sys.argv) > 1 else '/tmp/grid_values.jsonl'
TIMEOUT = float(sys.argv[2]) if len(sys.argv) > 2 else 600.0
TOPIC = sys.argv[3] if len(sys.argv) > 3 else '/wave/grid_stats'

f = open(OUT, 'w', buffering=1)  # 行缓冲：被 SIGTERM 终止也不丢已写数据
n = 0


def cb(msg):
    global n
    n += 1
    f.write(json.dumps({'seq': n, 'data': list(msg.data)}) + '\n')


rospy.init_node('values_collector', anonymous=True, disable_signals=True)
rospy.Subscriber(TOPIC, Float32MultiArray, cb, queue_size=5000)
t0 = time.time()
while not rospy.is_shutdown() and time.time() - t0 < TIMEOUT:
    time.sleep(0.2)
f.flush()
f.close()
print('collected=%d file=%s' % (n, OUT))
