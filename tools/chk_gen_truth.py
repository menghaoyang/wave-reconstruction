#!/usr/bin/env python3
"""读真值端 summary_gen / params_gen，确认 Ochi 双峰的真实 Tp 与 Hs。"""
import os

os.environ.setdefault("ROS_MASTER_URI", "http://localhost:11399")
import rospy
from std_msgs.msg import Float32MultiArray

res = {}


def mk(k):
    def cb(m):
        res[k] = list(m.data)
    return cb


rospy.init_node("chk_gen_truth", anonymous=True, disable_signals=True)
for t, k in (("/wave/summary_gen", "summary"), ("/wave/params_gen", "params"),
             ("/wave/summary_gen_h13", "h13")):
    rospy.Subscriber(t, Float32MultiArray, mk(k), queue_size=1)
t0 = rospy.Time.now()
while (rospy.Time.now() - t0).to_sec() < 20:
    if len(res) >= 3:
        break
    rospy.sleep(0.2)
for k, v in res.items():
    print("%-8s : %s" % (k, ["%.4f" % x for x in v]))
