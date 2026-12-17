#!/usr/bin/env python3
"""在数值仿真中检验动态姿态补偿是否正确。

思路
----
生成端对点云施加已知旋转 ``p_rot = R_applied · p_true``，并把**同一个**姿态
以 sensor_msgs/Imu.orientation 发布。补偿链若正确，处理端应恢复出 ``p_true``：

    compensated  ?=  R_applied⁻¹ · rotated

于是可以在**不依赖波面真值**的情况下直接判定补偿对错：
  · Kabsch(rotated → compensated) 是否等于 R_applied⁻¹
  · 逐点残差 ‖R_applied⁻¹·rotated − compensated‖ 是否到毫米级
  · compensated 点云的平面拟合倾角是否 ≈ 0（rotated 应等于施加倾角）

用法: python3 tools/dyncomp_sim_probe.py --duration 40
"""
from __future__ import annotations

import argparse
import math
import sys
import threading
import time

import numpy as np
import rospy
from sensor_msgs.msg import Imu, PointCloud2

try:  # noqa: F401
    from sensor_msgs import point_cloud2 as pc2
except Exception:  # pragma: no cover
    pc2 = None


def quat_to_matrix(q) -> np.ndarray:
    x, y, z, w = (float(v) for v in q)
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-12:
        return np.eye(3)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ], dtype=np.float64)


def kabsch(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """求 R 使 b ≈ a @ R.T。"""
    h = a.T @ b
    u, _s, vt = np.linalg.svd(h)
    d = np.sign(np.linalg.det(vt.T @ u.T))
    return vt.T @ np.diag([1.0, 1.0, d]) @ u.T


def rot_angle_deg(r: np.ndarray) -> float:
    tr = float(np.trace(r))
    return math.degrees(math.acos(max(-1.0, min(1.0, (tr - 1.0) / 2.0))))


def plane_tilt_deg(pts: np.ndarray):
    """最小二乘 z = a·x + b·y + c，返回 (倾角°, 法向, RMS 残差 m)。"""
    if pts.shape[0] < 10:
        return float("nan"), np.array([0.0, 0.0, 1.0]), float("nan")
    a = np.column_stack([pts[:, 0], pts[:, 1], np.ones(pts.shape[0])])
    coef, *_ = np.linalg.lstsq(a, pts[:, 2], rcond=None)
    grad = np.array([coef[0], coef[1]])
    normal = np.array([-coef[0], -coef[1], 1.0])
    normal = normal / np.linalg.norm(normal)
    resid = pts[:, 2] - a @ coef
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, abs(normal[2])))))
    return tilt, normal, float(np.sqrt(np.mean(resid ** 2)))


class Probe:
    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.imu = {}          # int(ns) -> np.ndarray(3,3)
        self.rot = {}          # int(ns) -> np.ndarray(N,3)
        self.cmp = {}          # int(ns) -> np.ndarray(N,3)
        rospy.Subscriber("/livox/imu", Imu, self._on_imu, queue_size=400)
        rospy.Subscriber("/livox/lidar_rotated", PointCloud2, self._on_rot, queue_size=20)
        rospy.Subscriber("/livox/lidar_compensated", PointCloud2, self._on_cmp, queue_size=20)

    @staticmethod
    def _ns(msg) -> int:
        return int(msg.header.stamp.to_nsec())

    def _on_imu(self, msg: Imu) -> None:
        q = msg.orientation
        with self.lock:
            self.imu[self._ns(msg)] = quat_to_matrix([q.x, q.y, q.z, q.w])

    def _decode(self, msg: PointCloud2) -> np.ndarray:
        rows = list(pc2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True))
        if not rows:
            return np.zeros((0, 3), dtype=np.float64)
        return np.asarray(rows, dtype=np.float64).reshape(-1, 3)

    def _on_rot(self, msg: PointCloud2) -> None:
        pts = self._decode(msg)
        with self.lock:
            self.rot[self._ns(msg)] = pts

    def _on_cmp(self, msg: PointCloud2) -> None:
        pts = self._decode(msg)
        with self.lock:
            self.cmp[self._ns(msg)] = pts


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--duration", type=float, default=40.0)
    ap.add_argument("--max-frames", type=int, default=120)
    args = ap.parse_args()

    rospy.init_node("dyncomp_sim_probe", anonymous=True, disable_signals=True)
    p = Probe()
    t0 = rospy.get_time()
    while rospy.get_time() - t0 < args.duration and not rospy.is_shutdown():
        time.sleep(0.2)

    with p.lock:
        rot = dict(p.rot)
        cmp_ = dict(p.cmp)
        imu = dict(p.imu)

    common = sorted(set(rot) & set(cmp_))
    print(f"\n{'=' * 74}")
    print("0) 数据到达")
    print("=" * 74)
    print(f"  /livox/imu 帧数            = {len(imu)}")
    print(f"  /livox/lidar_rotated 帧数  = {len(rot)}")
    print(f"  /livox/lidar_compensated   = {len(cmp_)}")
    print(f"  同戳成对帧数               = {len(common)}")
    if not imu:
        print("  ✗ 生成端没有发布 /livox/imu ⇒ 动态补偿未被激励")
        return 2
    if len(common) < 5:
        print("  ✗ 成对帧不足，无法判定")
        return 3

    imu_keys = np.array(sorted(imu))

    def nearest_rot(ns: int):
        i = int(np.searchsorted(imu_keys, ns))
        cand = [c for c in (i - 1, i, i + 1) if 0 <= c < len(imu_keys)]
        if not cand:
            return None
        best = min(cand, key=lambda c: abs(int(imu_keys[c]) - ns))
        return imu[int(imu_keys[best])], abs(int(imu_keys[best]) - ns)

    print(f"\n{'=' * 74}")
    print("1) 逐帧核对：compensated ?= rotated · R_appliedᵀ")
    print("=" * 74)
    print(f"  {'帧':>4}{'点数':>6}{'施加倾角°':>11}{'Kabsch角°':>11}"
          f"{'角度差°':>10}{'逐点RMS m':>12}{'rotated倾角°':>13}{'comp倾角°':>11}")

    ang_err = []
    rms_res = []
    tilt_rot = []
    tilt_cmp = []
    rows = 0
    for ns in common[: args.max_frames]:
        r = rot[ns]
        c = cmp_[ns]
        if r.shape[0] < 20 or r.shape[0] != c.shape[0]:
            continue
        got = nearest_rot(ns)
        if got is None:
            continue
        r_app, dt_ns = got
        if dt_ns > 60_000_000:      # 60 ms 内无姿态，跳过
            continue

        # 期望：生成端现在按 p_lidar_row = p_level_row · R_w 生成点云，
        # 因此补偿应为 rotated @ R_wᵀ。
        expected = r @ r_app.T
        rms = float(np.sqrt(np.mean(np.sum((expected - c) ** 2, axis=1))))

        # Kabsch 返回 R 使得 comp = R · rotated（列向量），应为 R_w
        r_meas = kabsch(r, c)
        ang = rot_angle_deg(r_meas.T @ r_app)

        t_r, _n, _rr = plane_tilt_deg(r)
        t_c, _n2, _rc = plane_tilt_deg(c)
        applied_tilt = rot_angle_deg(r_app)

        ang_err.append(ang)
        rms_res.append(rms)
        tilt_rot.append(t_r)
        tilt_cmp.append(t_c)
        rows += 1
        if rows <= 12:
            print(f"  {rows:>4}{r.shape[0]:>6}{applied_tilt:>11.3f}{rot_angle_deg(r_meas):>11.3f}"
                  f"{ang:>10.3f}{rms:>12.5f}{t_r:>13.3f}{t_c:>11.3f}")

    if not rows:
        print("  ✗ 没有可用的成对帧")
        return 3

    ang_err = np.array(ang_err)
    rms_res = np.array(rms_res)
    print(f"\n  样本 {rows} 帧")
    print(f"  施加倾角范围         : {min(tilt_rot):.2f}° ~ {max(tilt_rot):.2f}°")
    print(f"  Kabsch 与期望的角度差: 中位 {np.median(ang_err):.4f}°  "
          f"p95 {np.percentile(ang_err, 95):.4f}°  最大 {ang_err.max():.4f}°")
    print(f"  逐点残差 RMS         : 中位 {np.median(rms_res) * 1e3:.3f} mm  "
          f"p95 {np.percentile(rms_res, 95) * 1e3:.3f} mm  最大 {rms_res.max() * 1e3:.3f} mm")
    print(f"  rotated 平面倾角      : 中位 {np.median(tilt_rot):.3f}°")
    print(f"  compensated 平面倾角  : 中位 {np.median(tilt_cmp):.3f}°")

    print(f"\n{'=' * 74}")
    print("2) 判定")
    print("=" * 74)
    ok_ang = np.percentile(ang_err, 95) < 0.5
    ok_rms = np.percentile(rms_res, 95) < 0.01
    ok_flat = np.median(tilt_cmp) < 1.0
    for label, ok, detail in (
        ("补偿旋转与施加旋转一致", ok_ang,
         f"p95 角度差 {np.percentile(ang_err, 95):.4f}°（阈值 0.5°）"),
        ("逐点还原到水平面", ok_rms,
         f"p95 RMS {np.percentile(rms_res, 95) * 1e3:.3f} mm（阈值 10 mm）"),
        ("补偿后点云接近水平", ok_flat,
         f"平面倾角中位 {np.median(tilt_cmp):.3f}°（阈值 1°）"),
    ):
        print(f"  [{'PASS' if ok else 'FAIL'}] {label:22s} {detail}")
    all_ok = ok_ang and ok_rms and ok_flat
    print(f"\n  总体: {'动态补偿在数值仿真中正确' if all_ok else '动态补偿存在问题'}")
    print("=" * 74)
    return 0 if all_ok else 1


if __name__ == "__main__":
    sys.exit(main())
