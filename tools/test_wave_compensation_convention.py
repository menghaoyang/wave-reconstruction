#!/usr/bin/env python3
"""动态姿态补偿的方向/约定回归测试（不依赖 ROS、不依赖仿真生成端）。

物理约定（必须与真实船载 LiDAR 一致）
------------------------------------
设 R_w 为**传感器相对世界（水平）系**的姿态（body→world）。
船体姿态为 R_w 时，水平海面上一点 p_level 在传感器系中测得

    p_lidar = R_wᵀ · p_level          （行向量形式：p_lidar_row = p_level_row · R_w）

处理端的 `rotated` 再来一个静态安装倾角：``rotated = R_static · p_lidar``。
补偿的目标是恢复 ``p_level``。用生产代码里的量：

    q_rel   = q_zero⁻¹ ⊗ q_cur
    R_rel   = quaternion_to_matrix3(q_rel)
    R_delta = R_static · R_tilt · R_staticᵀ
    rot_comp_matrix = R_deltaᵀ                    （points @ rot_comp_matrix）

在 ``R_zero ≈ R_static`` 的近似下应有 ``compensated == p_level``。
本测试用真实函数验证这一点，从而把"处理器数学是否正确"与"仿真生成端
施加旋转的方向是否与它自己发布的 IMU 一致"两件事分开。
"""
import os
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, "..", "src", "chapter10_tutorials", "src")
sys.path.insert(0, SRC)

import wave_pose_tf as pose_tf  # noqa: E402
import wave_reconstruction_preprocess as prep  # noqa: E402


def _rot(axis: str, deg: float) -> np.ndarray:
    r = np.deg2rad(deg)
    c, s = np.cos(r), np.sin(r)
    if axis == "x":
        return np.array([[1, 0, 0], [0, c, -s], [0, s, c]], dtype=float)
    if axis == "y":
        return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]], dtype=float)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]], dtype=float)


def _mat_to_quat(r: np.ndarray) -> np.ndarray:
    """矩阵 → 四元数 (x, y, z, w)，与 quaternion_to_matrix3 互逆。"""
    m = np.asarray(r, dtype=float)
    tr = np.trace(m)
    if tr > 0.0:
        s = np.sqrt(tr + 1.0) * 2.0
        w = 0.25 * s
        x = (m[2, 1] - m[1, 2]) / s
        y = (m[0, 2] - m[2, 0]) / s
        z = (m[1, 0] - m[0, 1]) / s
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = np.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2.0
        w = (m[2, 1] - m[1, 2]) / s
        x = 0.25 * s
        y = (m[0, 1] + m[1, 0]) / s
        z = (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] > m[2, 2]:
        s = np.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2.0
        w = (m[0, 2] - m[2, 0]) / s
        x = (m[0, 1] + m[1, 0]) / s
        y = 0.25 * s
        z = (m[1, 2] + m[2, 1]) / s
    else:
        s = np.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2.0
        w = (m[1, 0] - m[0, 1]) / s
        x = (m[0, 2] + m[2, 0]) / s
        y = (m[1, 2] + m[2, 1]) / s
        z = 0.25 * s
    q = np.array([x, y, z, w], dtype=float)
    return q / np.linalg.norm(q)


def _quat_conj(q):
    return np.array([-q[0], -q[1], -q[2], q[3]], dtype=float)


def _quat_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return np.array([
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ], dtype=float)


def _make_level_points(n: int = 200, seed: int = 0) -> np.ndarray:
    rng = np.random.default_rng(seed)
    x = rng.uniform(-20.0, 20.0, n)
    y = rng.uniform(-10.0, 10.0, n)
    z = 0.8 * np.sin(0.15 * x) * np.cos(0.12 * y)   # 任意非平面，便于判定
    return np.column_stack([x, y, z])


def _compensate(rotated: np.ndarray, r_static: np.ndarray, r_world: np.ndarray,
                r_zero: np.ndarray) -> np.ndarray:
    """复刻 _on_rot_imu 中 sensor 口径的补偿计算（生产公式）。"""
    q_zero = _mat_to_quat(r_zero)
    q_cur = _mat_to_quat(r_world)
    q_rel = _quat_mul(_quat_conj(q_zero), q_cur)
    r_rel = pose_tf.quaternion_to_matrix3(q_rel)
    # 无 imu_zero_up 时 R_tilt = R_rel（与 imu_zero_enable=false 一致）
    r_delta = r_static @ r_rel @ r_static.T
    # 剥离世界系 yaw（与生产代码一致）
    yaw = np.arctan2(float(r_delta[1, 0]), float(r_delta[0, 0]))
    cz, sz = np.cos(-yaw), np.sin(-yaw)
    r_z_inv = np.array([[cz, -sz, 0.0], [sz, cz, 0.0], [0.0, 0.0, 1.0]])
    r_delta = r_z_inv @ r_delta
    rot_comp_matrix = np.asarray(r_delta.T, dtype=np.float32)
    return prep._apply_rotation_compensation_matrix(rotated, rot_comp_matrix)


class CompensationDirectionTest(unittest.TestCase):
    def test_no_static_tilt_recovers_level(self):
        """无静态倾角：补偿后 z 分量应严格还原（yaw 按设计剥离，不影响 z）。"""
        p_level = _make_level_points()
        r_world = _rot("x", 8.0) @ _rot("y", 6.0)
        # 传感器测得：p_lidar_row = p_level_row · R_w
        rotated = p_level @ r_world
        r_static = np.eye(3)
        comp = _compensate(rotated, r_static, r_world, np.eye(3))
        err_z = float(np.max(np.abs(comp[:, 2] - p_level[:, 2])))
        rad_in = np.hypot(p_level[:, 0], p_level[:, 1])
        rad_out = np.hypot(comp[:, 0], comp[:, 1])
        err_r = float(np.max(np.abs(rad_out - rad_in)))
        self.assertLess(err_z, 1e-4, f"无静态倾角时 z 残差 {err_z:.6f} m")
        self.assertLess(err_r, 1e-3, f"无静态倾角时水平半径残差 {err_r:.6f} m")

    def test_static_tilt_recovers_level(self):
        """带静态安装倾角：rotated = R_static·p_lidar 后仍应还原 z。"""
        p_level = _make_level_points(seed=1)
        r_static = pose_tf.fixed_tilt_matrix(40.16)
        r_zero = r_static.copy()
        r_delta_true = _rot("x", 5.0) @ _rot("y", -4.0)
        r_world = r_delta_true @ r_static
        p_lidar = p_level @ r_world
        rotated = p_lidar @ r_static.T
        comp = _compensate(rotated, r_static, r_world, r_zero)
        err_z = float(np.max(np.abs(comp[:, 2] - p_level[:, 2])))
        self.assertLess(err_z, 1e-4, f"静态倾角下 z 残差 {err_z:.6f} m")

    def test_wrong_sense_doubles_tilt(self):
        """反证：若生成端把点云按 R_w 正向旋转（而非 R_wᵀ），补偿会叠加两次。"""
        p_level = _make_level_points(seed=2)
        r_world = _rot("x", 9.0)
        rotated_wrong = p_level @ r_world.T          # 生成端 rot_enable 的现状
        comp = _compensate(rotated_wrong, np.eye(3), r_world, np.eye(3))
        err_z = float(np.max(np.abs(comp[:, 2] - p_level[:, 2])))
        self.assertGreater(err_z, 1.0,
                           "该反证用例应显著偏离水平（说明方向相反）")


if __name__ == "__main__":
    unittest.main(verbosity=2)
