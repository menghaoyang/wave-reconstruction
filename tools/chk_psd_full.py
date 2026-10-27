#!/usr/bin/env python3
"""dump 全带 probe_grid 谱 + Hm0 口径，判断低频泄漏有多严重。"""
import os

os.environ.setdefault("ROS_MASTER_URI", "http://localhost:11311")
import numpy as np
import rospy
from std_msgs.msg import Float32MultiArray

res = {}


def cb_sp(m):
    n = int(m.layout.dim[0].size) if m.layout.dim else len(m.data) // 2
    a = np.asarray(m.data, dtype=float)
    res["f"] = a[:n]
    res["S"] = a[n:]


def cb_pg(m):
    res["pg"] = list(m.data)


rospy.init_node("chk_psd_full", anonymous=True, disable_signals=True)
rospy.Subscriber("/wave/probe_grid_spectrum", Float32MultiArray, cb_sp, queue_size=1)
rospy.Subscriber("/wave/probe_grid_params", Float32MultiArray, cb_pg, queue_size=1)
t0 = rospy.Time.now()
while not rospy.is_shutdown() and (rospy.Time.now() - t0).to_sec() < 40:
    if "S" in res and "pg" in res:
        break
    rospy.sleep(0.2)

if "S" not in res:
    raise SystemExit("无谱")
f, S = res["f"], res["S"]
df = float(f[1] - f[0])
m0 = float(np.sum(S) * df)
print("nf=%d  df=%.6f Hz  f_max=%.3f Hz" % (f.size, df, f[-1]))
print("参数 = [Hm0=%.3f Tp=%.3f Tm=%.3f used=%d total=%d]" % tuple(res["pg"][:5]))
print("全带 m0=%.4f → Hm0=%.3f" % (m0, 4 * np.sqrt(max(m0, 0))))
for lo, hi in ((0.0, 0.02), (0.02, 0.035), (0.035, 0.07), (0.07, 0.30), (0.30, 0.5),
               (0.5, 5.0)):
    sel = (f >= lo) & (f < hi)
    e = float(np.sum(S[sel]) * df)
    print("  %5.3f–%5.3f Hz : E=%.4f m²  Hm0_eq=%.3f  max S=%.4g"
          % (lo, hi, e, 4 * np.sqrt(max(e, 0)), float(np.max(S[sel])) if sel.any() else 0))
sel = (f >= 0.03) & (f <= 0.35)
ip = int(np.argmax(S * sel))
print("波带峰: f=%.4f Hz  S=%.4g  Tp=%.2f s" % (f[ip], S[ip], 1.0 / f[ip]))
print("S(f) 采样 0.01–0.5 Hz 每 0.02 Hz:")
for ff in np.arange(0.01, 0.51, 0.02):
    i = int(round(ff / df))
    if 0 <= i < f.size:
        print("   %.3f Hz : %.5g" % (f[i], S[i]))
