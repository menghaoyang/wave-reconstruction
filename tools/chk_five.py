#!/usr/bin/env python3
"""对比：params / tm01 / spectrum / psd / norm 五路是否都在发。"""
import os

os.environ.setdefault("ROS_MASTER_URI", "http://localhost:11311")
import rospy
from std_msgs.msg import Float32, Float32MultiArray

cnt = {}


def mk(k):
    def cb(m):
        cnt[k] = cnt.get(k, 0) + 1
        cnt[k + "_last"] = (len(m.data) if hasattr(m, "data") and
                            hasattr(m.data, "__len__") else 1)
    return cb


rospy.init_node("chk_five", anonymous=True, disable_signals=True)
rospy.Subscriber("/wave/probe_grid_params", Float32MultiArray, mk("params"), queue_size=5)
rospy.Subscriber("/wave/probe_grid_tm01", Float32, mk("tm01"), queue_size=5)
rospy.Subscriber("/wave/probe_grid_spectrum", Float32MultiArray, mk("spec"), queue_size=5)
rospy.Subscriber("/wave/probe_grid_spec_psd", Float32MultiArray, mk("psd"), queue_size=5)
rospy.Subscriber("/wave/probe_grid_spec_norm", Float32MultiArray, mk("norm"), queue_size=5)
rospy.sleep(35)
for k in ("params", "tm01", "spec", "psd", "norm"):
    print("%-7s n=%-3d last_len=%s" % (k, cnt.get(k, 0), cnt.get(k + "_last")))
