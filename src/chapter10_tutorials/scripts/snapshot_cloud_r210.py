#!/usr/bin/env python3
"""第 2.10 轮点云快照记录器：订阅 /livox/lidar，定期存一份点云到 .npz。

用途：m0/m1/m2 三种空白模式的"点云对比"图件素材（俯视高程对比）。

用法：
  python3 snapshot_cloud_r210.py --out /path/dir --period 10 --max 40
输出：<out>/snap_<seq>_t<stamp>.npz，含 t(float64), x/y/z(float32)。
"""
import argparse
import os
import sys

import numpy as np

import rospy
from sensor_msgs.msg import PointCloud2


def cloud_to_arrays(msg):
    """PointCloud2 → (t, x, y, z)；按字段偏移解析 float32，不依赖 point_cloud2 库。"""
    fields = {f.name: f for f in msg.fields}
    step = msg.point_step
    n = msg.width * msg.height
    buf = np.frombuffer(msg.data, dtype=np.uint8)
    cols = []
    for name in ("x", "y", "z"):
        f = fields[name]
        dt = np.dtype(np.float32 if f.datatype == 7 else np.float64)
        cols.append(np.frombuffer(buf, dtype=dt, count=n, offset=f.offset)
                    if step == dt.itemsize * 1 else
                    _strided(buf, n, step, f.offset, dt))
    return float(msg.header.stamp.to_sec()), tuple(cols)


def _strided(buf, n, step, offset, dt):
    """point_step > 字段大小时按跨步取列。"""
    raw = buf.reshape(n, step)[:, offset:offset + dt.itemsize]
    return raw.copy().view(dt).ravel()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--topic", default="/livox/lidar")
    ap.add_argument("--period", type=float, default=10.0, help="快照间隔（s）")
    ap.add_argument("--max", type=int, default=40, help="最多保存份数")
    args = ap.parse_args()

    os.makedirs(args.out, exist_ok=True)
    rospy.init_node("snapshot_cloud_r210", anonymous=True, disable_signals=True)
    state = {"seq": 0, "last": None, "count": 0}

    def on_cloud(msg):
        if state["count"] >= args.max:
            return
        now = rospy.Time.now().to_sec()
        if state["last"] is not None and now - state["last"] < args.period:
            return
        state["last"] = now
        try:
            t, (x, y, z) = cloud_to_arrays(msg)
        except Exception as exc:  # noqa: BLE001
            rospy.logwarn("snapshot parse fail: %s", exc)
            return
        seq = state["seq"]
        path = os.path.join(args.out, f"snap_{seq:03d}_t{int(t)}.npz")
        np.savez_compressed(path, t=t, x=x, y=y, z=z)
        state["seq"] += 1
        state["count"] += 1
        rospy.loginfo("snapshot %d saved: %d pts -> %s", seq, x.size, path)

    rospy.Subscriber(args.topic, PointCloud2, on_cloud, queue_size=1)
    rospy.loginfo("snapshot_cloud_r210: out=%s period=%.1fs max=%d",
                  args.out, args.period, args.max)
    while not rospy.is_shutdown() and state["count"] < args.max:
        rospy.sleep(0.5)
    rospy.loginfo("snapshot_cloud_r210: done (%d)", state["count"])


if __name__ == "__main__":
    sys.exit(main())
