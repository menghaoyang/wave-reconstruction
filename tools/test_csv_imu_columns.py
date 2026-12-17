#!/usr/bin/env python3
"""R6.26 快速验证：CSV 节点新增的两路 IMU 转角。"""
import os
import sys
import math

_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(_HERE),
                                "src", "chapter10_tutorials", "src"))

import wave_estimators_csv as W


def test_quat_identity():
    r, p, y = W._quat_to_euler_deg((0.0, 0.0, 0.0, 1.0))
    assert abs(r) < 1e-9 and abs(p) < 1e-9 and abs(y) < 1e-9, (r, p, y)
    print("  单位四元数 -> (0,0,0) deg           OK")


def test_quat_90_yaw():
    # 绕 z 轴 90°: q = (0,0,sin45,cos45)
    s = math.sin(math.radians(45.0))
    c = math.cos(math.radians(45.0))
    r, p, y = W._quat_to_euler_deg((0.0, 0.0, s, c))
    assert abs(y - 90.0) < 1e-6, y
    assert abs(r) < 1e-6 and abs(p) < 1e-6, (r, p)
    print("  绕Z 90度 -> yaw=90 deg              OK")


def test_quat_30_roll():
    s = math.sin(math.radians(15.0))
    c = math.cos(math.radians(15.0))
    r, p, y = W._quat_to_euler_deg((s, 0.0, 0.0, c))
    assert abs(r - 30.0) < 1e-6, r
    print("  绕X 30度 -> roll=30 deg             OK")


def test_header_has_six_new_columns():
    # 不启动 rospy：直接检查 _header 的静态内容
    import inspect
    src = inspect.getsource(W.WaveEstimatorsCsv._header)
    need = ["imu_livox_roll_deg", "imu_livox_pitch_deg", "imu_livox_yaw_deg",
            "imu_wit_roll_deg", "imu_wit_pitch_deg", "imu_wit_yaw_deg"]
    for n in need:
        assert n in src, "缺列 %s" % n
    print("  _header 含 6 个 IMU 列             OK")


def test_row_extends_by_six():
    src = open(os.path.join(_HERE, "..", "src", "chapter10_tutorials", "src",
                            "wave_estimators_csv.py")).read()
    assert 'row.extend(self._imu_triplet("livox"))' in src
    assert 'row.extend(self._imu_triplet("wit"))' in src
    print("  _on_timer 追加两路三元组            OK")


if __name__ == "__main__":
    print("R6.26 CSV IMU 六列验证")
    test_quat_identity()
    test_quat_90_yaw()
    test_quat_30_roll()
    test_header_has_six_new_columns()
    test_row_extends_by_six()
    print("全部通过")
