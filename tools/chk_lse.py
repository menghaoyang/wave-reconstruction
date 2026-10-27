#!/usr/bin/env python3
"""读 /wave/lse_spectrum 与 /wave/lse_spec_calib，确认 R3.6 主口径健康。"""
import os

os.environ.setdefault("ROS_MASTER_URI", "http://localhost:11311")
import rospy
from std_msgs.msg import Float32, Float32MultiArray

rospy.init_node("chk_lse", anonymous=True, disable_signals=True)
res = {}


def cb_lse(m):
    res["lse"] = list(m.data)
    res["lse_label"] = m.layout.dim[0].label if m.layout.dim else "?"


rospy.Subscriber("/wave/lse_spectrum", Float32MultiArray, cb_lse, queue_size=1)
rospy.Subscriber("/wave/lse_spec_calib", Float32,
                 lambda m: res.setdefault("k", m.data), queue_size=1)
t0 = rospy.Time.now()
while (rospy.Time.now() - t0).to_sec() < 200:
    if "lse" in res and "k" in res:
        break
    rospy.sleep(0.5)
print("label:", res.get("lse_label"))
if "lse" in res:
    print("lse  :", ["%.4f" % x for x in res["lse"]])
if "k" in res:
    print("k    : %.4f" % res["k"])
