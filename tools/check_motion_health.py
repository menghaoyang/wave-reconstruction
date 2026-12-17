#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""运动矩阵健康检查：证明姿态非零且动态补偿确实把点云拉回水平。

对同一条链路分别采样：
  - /wave/rot_angles          实际发布的姿态角（度）
  - /livox/lidar              生成端施加姿态后的点云（传感器系）
  - /livox/lidar_compensated  重建端补偿后的点云（应为水平面）

对每帧点云拟合平面 z = a·x + b·y + c，倾角 = atan(sqrt(a²+b²))。
若补偿正确：compensated 的倾角应显著小于 lidar 的倾角，并与 |rot_angles| 同量级。

用法: python3 tools/check_motion_health.py [采样秒数]
"""
import math
import sys

import numpy as np

import rospy
from sensor_msgs.msg import Imu, PointCloud2
from std_msgs.msg import Float32MultiArray


def cloud_xyz(msg):
    names = [f.name for f in msg.fields]
    if not all(k in names for k in ("x", "y", "z")):
        return None
    n = msg.width * msg.height
    step = msg.point_step
    buf = np.frombuffer(msg.data, dtype=np.uint8)
    if n == 0 or buf.size < n * step:
        return None
    arr = np.zeros((n, 3), dtype=np.float64)
    for i, key in enumerate(("x", "y", "z")):
        off = msg.fields[names.index(key)].offset
        raw = np.lib.stride_tricks.as_strided(
            buf[off:], shape=(n, 4), strides=(step, 1))
        arr[:, i] = raw.copy().view(np.float32).ravel()
    ok = np.all(np.isfinite(arr), axis=1)
    return arr[ok]


def tilt_deg(points):
    if points is None or points.shape[0] < 12:
        return float("nan")
    x, y, z = points[:, 0], points[:, 1], points[:, 2]
    A = np.column_stack([x, y, np.ones_like(x)])
    try:
        coef, *_ = np.linalg.lstsq(A, z, rcond=None)
    except np.linalg.LinAlgError:
        return float("nan")
    return math.degrees(math.atan(math.hypot(float(coef[0]), float(coef[1]))))


def analytic_wave_tilt(rospy_module):
    """用生成端分量解析算出“纯波面”本身的平面拟合倾角中位值。

    补偿正确时，补偿后点云应当≈纯波面（而不是≈0）：波浪表面本身有局部倾斜，
    所以残差为零不是判据；判据是“补偿后 ≈ 纯波面，且远小于未补偿”。
    """
    comps = rospy_module.get_param("/wave_motion_pub/components", [])
    if not isinstance(comps, list) or not comps:
        return float("nan")
    rng = np.random.default_rng(11)
    tilts = []
    for t in np.arange(0.0, 40.0, 2.0):
        px = rng.uniform(-3.0, 3.0, 36)
        py = rng.uniform(-3.0, 3.0, 36)
        pz = np.zeros_like(px)
        for comp in comps:
            if len(comp) < 5:
                continue
            amp, wl, period, deg, ph = (float(v) for v in comp[:5])
            if wl <= 0.0 or period <= 0.0:
                continue
            k = 2.0 * math.pi / wl
            w = 2.0 * math.pi / period
            th = math.radians(deg)
            pz += amp * np.sin(k * (math.cos(th) * px + math.sin(th) * py)
                               + ph - w * t)
        A = np.column_stack([px, py, np.ones_like(px)])
        coef, *_ = np.linalg.lstsq(A, pz, rcond=None)
        tilts.append(math.degrees(math.atan(math.hypot(coef[0], coef[1]))))
    return float(np.median(tilts)) if tilts else float("nan")


def main():
    duration = float(sys.argv[1]) if len(sys.argv) > 1 else 20.0
    rospy.init_node("motion_health", anonymous=True)
    raw_tilt, comp_tilt, rot_mag = [], [], []

    def on_raw(msg):
        v = tilt_deg(cloud_xyz(msg))
        if math.isfinite(v):
            raw_tilt.append(v)

    def on_comp(msg):
        v = tilt_deg(cloud_xyz(msg))
        if math.isfinite(v):
            comp_tilt.append(v)

    def on_rot(msg):
        # 生成器在 /wave/rot_angles 上发布 sensor_msgs/Imu（orientation 已填）
        o = msg.orientation
        norm = math.sqrt(o.x * o.x + o.y * o.y + o.z * o.z + o.w * o.w)
        if norm < 1e-6:
            return
        qx, qy, qz, qw = o.x / norm, o.y / norm, o.z / norm, o.w / norm
        roll = math.atan2(2.0 * (qw * qx + qy * qz),
                          1.0 - 2.0 * (qx * qx + qy * qy))
        sinp = 2.0 * (qw * qy - qz * qx)
        pitch = math.asin(max(-1.0, min(1.0, sinp)))
        rot_mag.append(math.degrees(math.hypot(roll, pitch)))

    rospy.Subscriber("/livox/lidar", PointCloud2, on_raw, queue_size=5)
    rospy.Subscriber("/livox/lidar_compensated", PointCloud2, on_comp,
                     queue_size=5)
    rospy.Subscriber("/wave/rot_angles", Imu, on_rot, queue_size=20)
    # 兼容旧生成器：若同一话题以 Float32MultiArray 发布也能统计
    rospy.Subscriber("/wave/rot_angles_deg", Float32MultiArray,
                     lambda m: rot_mag.append(math.hypot(float(m.data[0]),
                                                         float(m.data[1])))
                     if m.data and len(m.data) >= 2 else None, queue_size=20)
    rospy.sleep(duration)

    def stat(vals):
        if not vals:
            return "NA"
        a = np.asarray(vals, dtype=float)
        return (f"n={a.size} median={np.median(a):.3f} "
                f"p95={np.percentile(a, 95):.3f} max={a.max():.3f}")

    print("rot_angles |roll,pitch| (deg): " + stat(rot_mag))
    print("raw lidar tilt          (deg): " + stat(raw_tilt))
    print("compensated tilt        (deg): " + stat(comp_tilt))
    wave_ref = analytic_wave_tilt(rospy)
    if math.isfinite(wave_ref):
        print(f"pure wave-surface tilt  (deg): {wave_ref:.3f}  ← 补偿后的应有量级")
    if raw_tilt and comp_tilt and rot_mag:
        r = float(np.median(raw_tilt))
        c = float(np.median(comp_tilt))
        g = float(np.median(rot_mag))
        print(f"\nRESULT: pose={g:.3f}  raw={r:.3f}  comp={c:.3f}"
              + (f"  wave_ref={wave_ref:.3f}" if math.isfinite(wave_ref) else ""))
        # 判据：补偿必须显著改善，且落到纯波面量级附近
        improved = c < 0.7 * r
        near_wave = (not math.isfinite(wave_ref)) or abs(c - wave_ref) <= 1.2
        verdict = "PASS" if (improved and near_wave) else "SUSPECT"
        print(f"improved={improved} near_wave={near_wave}  VERDICT={verdict}")


if __name__ == "__main__":
    main()
