#!/usr/bin/env python3
"""以 N 倍速率发布 /clock，用于把整条链路（生成端 + 重建端）按仿真时间加速。

用法: python3 fast_clock.py <speed> <duration_sim_s> [publish_hz] [t0_unix]

t0_unix 为共同的绝对起始墙钟时刻（Unix 秒）。双 master 场景下给两个实例传同一个
t0，即可保证两边的仿真时间严格一致；t0 在未来时会先等待再开始推进。

启动顺序很重要：
  1) roscore
  2) 保持 /use_sim_time=false 时启动本节点（否则 init_node 会等待 /clock 而死锁）
  3) rosparam set /use_sim_time true
  4) 启动生成端 / 重建端（它们读取 true，随后跟随 /clock 加速运行）

注意：仿真时间从 0 开始单调递增；生成端的 phase_lock_to_start 会以自身启动时刻
的仿真时间作为相位原点，因此仍自洽。
"""
import sys
import time

import rospy
from rosgraph_msgs.msg import Clock

SPEED = float(sys.argv[1]) if len(sys.argv) > 1 else 5.0
DURATION = float(sys.argv[2]) if len(sys.argv) > 2 else 600.0
PUB_HZ = float(sys.argv[3]) if len(sys.argv) > 3 else 50.0
T0 = float(sys.argv[4]) if len(sys.argv) > 4 else time.time()

rospy.init_node('fast_clock', anonymous=True, disable_signals=True)
pub = rospy.Publisher('/clock', Clock, queue_size=20)

while time.time() < T0 and not rospy.is_shutdown():
    time.sleep(0.05)

last = -1.0
while not rospy.is_shutdown():
    sim = (time.time() - T0) * SPEED
    if sim > DURATION:
        break
    msg = Clock()
    msg.clock.secs = int(sim)
    msg.clock.nsecs = int((sim - int(sim)) * 1e9)
    pub.publish(msg)
    last = sim
    time.sleep(1.0 / PUB_HZ)

print('fast_clock done: speed=%.1fx sim_reached=%.1fs wall=%.1fs'
      % (SPEED, last, time.time() - T0))
