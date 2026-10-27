#!/usr/bin/env python3
"""检查 /wave/probe_grid_spec_psd 与 norm 的实际数值形态（0–0.5 Hz 段）。"""
import os
import sys

os.environ.setdefault("ROS_MASTER_URI", "http://localhost:11311")
import rospy
from std_msgs.msg import Float32MultiArray

res = {}


def cb_norm(m):
    res.setdefault("norm", list(m.data))
    res.setdefault("norm_label", m.layout.dim[0].label if m.layout.dim else "?")


def cb_psd(m):
    res.setdefault("psd", list(m.data))
    res.setdefault("psd_label", m.layout.dim[0].label if m.layout.dim else "?")


rospy.init_node("chk_psd_vals", anonymous=True, disable_signals=True)
rospy.Subscriber("/wave/probe_grid_spec_psd", Float32MultiArray, cb_psd, queue_size=1)
rospy.Subscriber("/wave/probe_grid_spec_norm", Float32MultiArray, cb_norm, queue_size=1)
t0 = rospy.Time.now()
while not rospy.is_shutdown() and (rospy.Time.now() - t0).to_sec() < 30:
    if "psd" in res and "norm" in res:
        break
    rospy.sleep(0.2)

for k in ("psd", "norm"):
    if k not in res:
        print("%-4s : 无数据" % k)
        continue
    a = res[k]
    n = len(a)
    imax = max(range(n), key=lambda i: a[i])
    df = float(res[k + "_label"].split("=")[-1]) if "=" in res[k + "_label"] else 0.0
    pos = [i for i, v in enumerate(a) if v > 0]
    print("%-4s : n=%d  label=%s" % (k, n, res[k + "_label"]))
    print("       max=%.6g @ bin %d (f=%.4f Hz)  min=%.6g  非零 bin=%d  范围[%d..%d]"
          % (max(a), imax, imax * df, min(a), len(pos), pos[0] if pos else -1,
             pos[-1] if pos else -1))
    print("       前三峰: %s" % ", ".join(
        "%.5f@%.3fHz" % (a[i], i * df)
        for i in sorted(range(n), key=lambda i: -a[i])[:3]))
    # 峰值带通能量占比（0.03–0.30 Hz）
    lo = int(0.03 / df) if df else 0
    hi = int(0.30 / df) if df else n
    tot = sum(a) or 1.0
    print("       0.03–0.30Hz 能量占比 %.1f%%"
          % (100.0 * sum(a[lo:hi + 1]) / tot))
