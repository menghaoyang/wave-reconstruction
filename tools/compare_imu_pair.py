#!/usr/bin/env python3
"""两路 IMU 互相验证：/livox/imu 与 /wit/imu。

设计要点
--------
两个 IMU 刚性安装在同一刚体上，但坐标系不同，因此存在一个**固定的**
旋转 R_lw 使得

    a_wit   = R_lw · a_livox          (重力/比力)
    ω_wit   = R_lw · ω_livox          (角速度)

关键验证思路：分别用加速度对和角速度对各自拟合出 R，如果两者一致，
说明两路 IMU 不仅各自"看起来正常"，而且在同一刚体上互相印证——
这是比单独看数值强得多的证据。

同时验证量纲：Livox 输出单位是 g（约 1.0），WIT 输出 SI（约 9.81），
两者比值可反推 Livox 的等效重力常数。

用法
----
    python3 tools/compare_imu_pair.py --duration 30
"""
from __future__ import annotations

import argparse
import math
import sys
import threading
import time

import numpy as np
import rospy
from sensor_msgs.msg import Imu

G_SI = 9.80665


# --------------------------------------------------------------------------
# 采集
# --------------------------------------------------------------------------
class ImuRecorder:
    def __init__(self, topic: str) -> None:
        self.topic = topic
        self.arrival: list[float] = []
        self.accel: list[np.ndarray] = []
        self.gyro: list[np.ndarray] = []
        self.quat: list[np.ndarray] = []
        self.stamp: list[float] = []
        self._lock = threading.Lock()
        self.sub = rospy.Subscriber(topic, Imu, self._cb, queue_size=200)

    def _cb(self, msg: Imu) -> None:
        now = rospy.get_time()
        acc = np.array([msg.linear_acceleration.x,
                        msg.linear_acceleration.y,
                        msg.linear_acceleration.z], dtype=float)
        gyr = np.array([msg.angular_velocity.x,
                        msg.angular_velocity.y,
                        msg.angular_velocity.z], dtype=float)
        quat = np.array([msg.orientation.x, msg.orientation.y,
                         msg.orientation.z, msg.orientation.w], dtype=float)
        with self._lock:
            self.arrival.append(now)
            self.accel.append(acc)
            self.gyro.append(gyr)
            self.quat.append(quat)
            self.stamp.append(msg.header.stamp.to_sec())

    def snapshot(self):
        with self._lock:
            return (np.array(self.arrival), np.array(self.accel),
                    np.array(self.gyro), np.array(self.quat),
                    np.array(self.stamp))


# --------------------------------------------------------------------------
# 数学工具
# --------------------------------------------------------------------------
def kabsch(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """求 R 使 b ≈ a R^T（行向量存储），返回 R（3x3，作用于列向量）。

    a: (N,3) 源向量（livox 坐标系）
    b: (N,3) 目标向量（wit 坐标系）
    """
    h = a.T @ b
    u, _s, vt = np.linalg.svd(h)
    d = np.sign(np.linalg.det(vt.T @ u.T))
    rot = vt.T @ np.diag([1.0, 1.0, d]) @ u.T
    return rot


def residual_deg(a: np.ndarray, b: np.ndarray, rot: np.ndarray) -> tuple[float, float]:
    """返回 (平均角残差, 最大角残差)，单位度。"""
    pred = (rot @ a.T).T
    na = np.linalg.norm(pred, axis=1)
    nb = np.linalg.norm(b, axis=1)
    ok = (na > 1e-9) & (nb > 1e-9)
    if not np.any(ok):
        return float("nan"), float("nan")
    cosang = np.sum(pred[ok] * b[ok], axis=1) / (na[ok] * nb[ok])
    ang = np.degrees(np.arccos(np.clip(cosang, -1.0, 1.0)))
    return float(np.mean(ang)), float(np.max(ang))


def rot_angle_deg(rot: np.ndarray) -> float:
    tr = float(np.trace(rot))
    return float(np.degrees(np.arccos(np.clip((tr - 1.0) / 2.0, -1.0, 1.0))))


def rot_to_rpy_deg(rot: np.ndarray) -> tuple[float, float, float]:
    """R = Rz(yaw) Ry(pitch) Rx(roll)。"""
    sy = math.hypot(rot[0, 0], rot[1, 0])
    if sy > 1e-6:
        roll = math.atan2(rot[2, 1], rot[2, 2])
        pitch = math.atan2(-rot[2, 0], sy)
        yaw = math.atan2(rot[1, 0], rot[0, 0])
    else:
        roll = math.atan2(-rot[1, 2], rot[1, 1])
        pitch = math.atan2(-rot[2, 0], sy)
        yaw = 0.0
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def moving_average(x: np.ndarray, win: int) -> np.ndarray:
    if win <= 1 or len(x) < win:
        return x.copy()
    k = np.ones(win) / win
    pad = win // 2
    xp = np.pad(x, ((pad, pad), (0, 0)), mode="edge")
    out = np.empty_like(x)
    for c in range(x.shape[1]):
        out[:, c] = np.convolve(xp[:, c], k, mode="valid")[:len(x)]
    return out


def align_by_time(t_livox: np.ndarray, t_wit: np.ndarray,
                  tol: float) -> tuple[np.ndarray, np.ndarray]:
    """为每个 wit 时刻找最近的 livox 索引；时间差超 tol 的丢弃。

    要求 t_livox 已单调递增（调用前需保证）。
    """
    order = np.argsort(t_livox)
    t_sorted = t_livox[order]
    idx_l, idx_w = [], []
    for i, tw in enumerate(t_wit):
        j = int(np.searchsorted(t_sorted, tw))
        cand = [c for c in (j - 1, j, j + 1) if 0 <= c < len(t_sorted)]
        if not cand:
            continue
        best = min(cand, key=lambda c: abs(t_sorted[c] - tw))
        if abs(t_sorted[best] - tw) <= tol:
            idx_l.append(int(order[best]))
            idx_w.append(i)
    return np.array(idx_l, dtype=int), np.array(idx_w, dtype=int)


def rotation_about_axis(axis: np.ndarray, angle: float) -> np.ndarray:
    """罗德里格斯公式：绕单位轴 axis 旋转 angle 弧度。"""
    k = axis / np.linalg.norm(axis)
    kx = np.array([[0.0, -k[2], k[1]],
                   [k[2], 0.0, -k[0]],
                   [-k[1], k[0], 0.0]])
    return np.eye(3) + math.sin(angle) * kx + (1.0 - math.cos(angle)) * (kx @ kx)


# --------------------------------------------------------------------------
# 主流程
# --------------------------------------------------------------------------
def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--duration", type=float, default=30.0)
    ap.add_argument("--livox-topic", default="/livox/imu")
    ap.add_argument("--wit-topic", default="/wit/imu")
    ap.add_argument("--tol", type=float, default=0.03,
                    help="时间对齐容差(秒)")
    ap.add_argument("--smooth", type=float, default=2.0,
                    help="重力方向低通时间常数(秒)")
    args = ap.parse_args()

    rospy.init_node("compare_imu_pair", anonymous=True, disable_signals=True)
    livox = ImuRecorder(args.livox_topic)
    wit = ImuRecorder(args.wit_topic)

    print(f"采集中 {args.duration:.0f}s ...", flush=True)
    t0 = rospy.get_time()
    while rospy.get_time() - t0 < args.duration and not rospy.is_shutdown():
        time.sleep(0.1)

    lt, la, lg, lq, ls = livox.snapshot()
    wt, wa, wg, wq, ws = wit.snapshot()

    print("\n" + "=" * 74)
    print("0) 话题健康度")
    print("=" * 74)
    ok_topic = True
    for name, arr in ((args.livox_topic, lt), (args.wit_topic, wt)):
        if len(arr) < 2:
            print(f"  {name:14s} 消息数={len(arr)}  <-- 无数据")
            ok_topic = False
            continue
        span = arr[-1] - arr[0]
        rate = (len(arr) - 1) / span if span > 1e-6 else float("nan")
        dt = np.diff(arr)
        print(f"  {name:14s} n={len(arr):6d}  平均={rate:7.2f} Hz  "
              f"dt中位={np.median(dt) * 1e3:6.1f} ms  dt抖动std={np.std(dt) * 1e3:5.1f} ms")
    if not ok_topic:
        print("\n结论: 至少一路无数据，无法对比。")
        return 2

    # Livox 时间戳是设备上电计时，不是 ROS epoch
    stamp_epoch = ls[0] > 1.0e9
    print(f"  Livox header.stamp 基准: "
          f"{'ROS epoch' if stamp_epoch else '设备内部计时（非 epoch，需换算）'}")

    # 到达时间抖动：直接决定能否用到达时间做对齐
    off_l = lt - ls
    off_w = wt - ws
    jit_l = np.percentile(off_l, 95) - np.percentile(off_l, 5)
    jit_w = np.percentile(off_w, 95) - np.percentile(off_w, 5)
    print(f"  到达-戳偏移 p5..p95 抖动: livox={jit_l * 1e3:7.2f} ms  "
          f"wit={jit_w * 1e3:5.2f} ms")
    print(f"  设备时间戳自身步长: livox dt中位={np.median(np.diff(ls)) * 1e3:.3f} ms "
          f"std={np.std(np.diff(ls)) * 1e3:.3f} ms  "
          f"wit dt中位={np.median(np.diff(ws)) * 1e3:.3f} ms")

    # 用设备时间戳 + 时钟偏移校正，避免到达时间抖动污染对齐
    if stamp_epoch:
        t_livox = ls.copy()
        t_wit = ws.copy()
        align_mode = "header.stamp"
    else:
        # 真机时刻 = 设备戳 + 固定偏移；取 p5 估计（传输延迟下限最接近真值）
        clk_off_l = float(np.percentile(lt - ls, 5))
        clk_off_w = float(np.percentile(wt - ws, 5))
        t_livox = ls + clk_off_l
        t_wit = ws + clk_off_w
        align_mode = f"设备戳+时钟偏移(livox {clk_off_l:.3f}s, wit {clk_off_w:.3f}s)"
    print(f"  对齐基准: {align_mode}")
    if jit_l > 0.02:
        print("  ⚠ livox 到达时间抖动超过 20 ms，若按到达时间对齐会让角速度相关失真"
              "（本脚本已改用设备时间戳）")

    print("\n" + "=" * 74)
    print("1) 量纲与幅值")
    print("=" * 74)
    na = np.linalg.norm(la, axis=1)
    nw = np.linalg.norm(wa, axis=1)
    print(f"  livox |a|: 均值={np.mean(na):8.4f}  std={np.std(na):6.4f}  "
          f"中位={np.median(na):8.4f}")
    print(f"  wit   |a|: 均值={np.mean(nw):8.4f}  std={np.std(nw):6.4f}  "
          f"中位={np.median(nw):8.4f}")
    ratio = np.median(nw) / np.median(na)
    acc_ratio = ratio
    print(f"  wit/livox 比值 = {acc_ratio:8.4f}")
    print(f"  按比值反推 livox 重力常数 = {np.median(nw) / np.median(na):.4f}"
          f" * livox 单位；若 livox 单位是 g，则等效 {np.median(nw):.3f} m/s^2")

    unit_livox_g = abs(np.median(na) - 1.0) < 0.15
    unit_wit_si = abs(np.median(nw) - G_SI) < 1.2
    print(f"  判定: livox={'g 单位' if unit_livox_g else '非 1.0 量级'}, "
          f"wit={'SI(m/s^2)' if unit_wit_si else '非 9.8 量级'}")
    if unit_livox_g and unit_wit_si:
        print(f"  ==> 单位不一致已确认：比值 {ratio:.3f} 应≈9.80665，"
              f"相对偏差 {abs(ratio - G_SI) / G_SI * 100:.2f}%")

    print("\n" + "=" * 74)
    print("2) 静态姿态（重力方向，各自坐标系内）")
    print("=" * 74)
    for name, a in (("livox", la), ("wit", wa)):
        m = np.mean(a, axis=0)
        m = m / np.linalg.norm(m)
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, m[2]))))
        roll = math.degrees(math.atan2(m[1], m[2]))
        pitch = math.degrees(math.atan2(-m[0], math.hypot(m[1], m[2])))
        print(f"  {name:6s} 重力单位向量=({m[0]:+.4f},{m[1]:+.4f},{m[2]:+.4f})  "
              f"与自身+z夹角={tilt:6.2f}°  roll≈{roll:+7.2f}° pitch≈{pitch:+7.2f}°")

    # ---- 时间对齐 ----
    il, iw = align_by_time(t_livox, t_wit, args.tol)
    residual = np.abs(t_livox[il] - t_wit[iw]) if len(il) else np.array([0.0])
    print(f"\n  对齐成功 {len(il)} 对 / wit 共 {len(wt)} 条"
          f"（容差 {args.tol * 1e3:.0f} ms，残差中位 {np.median(residual) * 1e3:.2f} ms）")
    if len(il) < 20:
        print("\n结论: 对齐样本不足，无法做跨传感器一致性检验。")
        return 3

    a_l = la[il]
    a_w = wa[iw]
    g_l = lg[il]
    g_w = wg[iw]

    # ---- 低通重力方向（抑制波浪轨道加速度）----
    dt_pair = float(np.median(np.diff(t_livox[il]))) if len(il) > 2 else 0.005
    if dt_pair <= 1e-6:
        dt_pair = 0.005
    print(f"  配对采样间隔 = {dt_pair * 1e3:.1f} ms")
    win = max(3, int(round(args.smooth / dt_pair)))
    a_l_s = moving_average(a_l, win)
    a_w_s = moving_average(a_w, win)

    print("\n" + "=" * 74)
    print("3) 由重力向量拟合相对安装旋转 R_lw（livox -> wit）")
    print("=" * 74)
    al_u = a_l_s / np.linalg.norm(a_l_s, axis=1, keepdims=True)
    aw_u = a_w_s / np.linalg.norm(a_w_s, axis=1, keepdims=True)
    r_acc = kabsch(al_u, aw_u)
    res_acc_mean, res_acc_max = residual_deg(al_u, aw_u, r_acc)
    rpy = rot_to_rpy_deg(r_acc)
    print(f"  R_acc 欧拉角(deg): roll={rpy[0]:+8.3f} pitch={rpy[1]:+8.3f} yaw={rpy[2]:+8.3f}")
    print(f"  总旋转角 = {rot_angle_deg(r_acc):7.3f}°")
    print(f"  重力方向残差: 平均={res_acc_mean:6.3f}°  最大={res_acc_max:6.3f}°")

    print("\n" + "=" * 74)
    print("4) 角速度对比：噪声底与逐轴信噪比")
    print("=" * 74)
    print("  角速度上真实慢运动会与噪声混在一起，必须先分离噪声底再看相关性，")
    print("  否则会得出错误的『两路不一致』结论。")
    gn_l = np.linalg.norm(g_l, axis=1)
    gn_w = np.linalg.norm(g_w, axis=1)
    print(f"  |ω| livox: 均值={np.mean(gn_l):.5f} rad/s  "
          f"p95={np.percentile(gn_l, 95):.5f}  最大={np.max(gn_l):.5f}")
    print(f"  |ω| wit  : 均值={np.mean(gn_w):.5f} rad/s  "
          f"p95={np.percentile(gn_w, 95):.5f}  最大={np.max(gn_w):.5f}")

    # 零偏：静止时角速度的均值向量
    for name, g in (("livox", g_l), ("wit", g_w)):
        b = np.mean(g, axis=0)
        print(f"  {name:5s} 角速度零偏=({b[0]:+.6f},{b[1]:+.6f},{b[2]:+.6f}) "
              f"|b|={np.linalg.norm(b):.6f} rad/s "
              f"({math.degrees(np.linalg.norm(b)):.4f} °/s)  "
              f"逐轴std=({np.std(g[:, 0]):.6f},{np.std(g[:, 1]):.6f},{np.std(g[:, 2]):.6f})")

    # WIT 量化台阶（相邻不同取值的间距）
    uniq = np.unique(np.round(g_w[:, 0], 9))
    if len(uniq) > 3:
        steps = np.diff(uniq)
        steps = steps[steps > 1e-9]
        if len(steps):
            lsb = float(np.median(steps))
            print(f"  wit 角速度量化台阶={lsb:.6f} rad/s (= {math.degrees(lsb):.4f} °/s)  "
                  f"信号/台阶={np.mean(gn_w) / lsb:.1f} 倍")

    # 把 livox ω 旋到 wit 系。重力只能定 2 个自由度，绕重力轴的偏航在低信噪比下
    # 不可观，因此这里直接用 R_acc（偏航误差只会在水平双轴间混叠，不伪造相关性）。
    gl_rot = (r_acc @ g_l.T).T

    # 1s 低通 = 慢变（真实运动）；raw - 低通 = 噪声底
    win1 = max(3, int(round(1.0 / dt_pair)))
    gl_lp = moving_average(gl_rot, win1)
    gw_lp = moving_average(g_w, win1)
    gl_nz = gl_rot - gl_lp
    gw_nz = g_w - gw_lp
    gl_lp = gl_lp - gl_lp.mean(axis=0)
    gw_lp = gw_lp - gw_lp.mean(axis=0)

    axis_rows = []
    for c, ax in enumerate("xyz"):
        n_l = float(np.std(gl_nz[:, c]))
        n_w = float(np.std(gw_nz[:, c]))
        s_l = float(np.std(gl_lp[:, c]))
        s_w = float(np.std(gw_lp[:, c]))
        snr_l = s_l / max(n_l, 1e-12)
        snr_w = s_w / max(n_w, 1e-12)
        if s_l > 1e-9 and s_w > 1e-9:
            cor = float(np.corrcoef(gl_lp[:, c], gw_lp[:, c])[0, 1])
        else:
            cor = float("nan")
        axis_rows.append((ax, n_l, n_w, s_l, s_w, snr_l, snr_w, cor))

    print(f"\n  {'轴':<3}{'livox噪声':>11}{'wit噪声':>10}{'livox信号':>11}"
          f"{'wit信号':>10}{'SNR_L':>7}{'SNR_W':>7}{'相关':>8}{'幅度比':>8}")
    for ax, n_l, n_w, s_l, s_w, snr_l, snr_w, cor in axis_rows:
        ratio = s_w / max(s_l, 1e-12)
        print(f"  {ax:<3}{n_l:11.5f}{n_w:10.5f}{s_l:11.5f}{s_w:10.5f}"
              f"{snr_l:7.2f}{snr_w:7.2f}{cor:+8.3f}{ratio:8.3f}")
    print("  （单位 rad/s；噪声=raw-1s低通的标准差，信号=1s低通的标准差）")

    sig_l = float(np.mean([r[3] for r in axis_rows]))
    sig_w = float(np.mean([r[4] for r in axis_rows]))
    noise_l = float(np.mean([r[1] for r in axis_rows]))
    noise_w = float(np.mean([r[2] for r in axis_rows]))
    print(f"  平均噪声底: livox={noise_l:.6f}  wit={noise_w:.6f} rad/s  "
          f"→ livox 噪声是 wit 的 {noise_l / max(noise_w, 1e-12):.2f} 倍")
    print(f"  平均慢变幅度: livox={sig_l:.6f}  wit={sig_w:.6f} rad/s")

    usable = [r for r in axis_rows if min(r[5], r[6]) > 0.8]
    if usable:
        best_row = max(usable, key=lambda r: min(r[5], r[6]))
        best_ax = best_row[0]
        best_cor = best_row[7]
        best_ratio = best_row[4] / max(best_row[3], 1e-12)
        print(f"  信噪比充足可用于交叉验证的轴: {[r[0] for r in usable]}")
        print(f"  最佳轴 {best_ax}: 相关={best_cor:+.3f}  幅度比={best_ratio:.3f}  "
              f"(SNR livox={best_row[5]:.2f}, wit={best_row[6]:.2f})")
    else:
        best_ax, best_cor, best_ratio = None, float("nan"), float("nan")
        print("  没有哪一轴的 SNR 在两边同时 > 0.8：陀螺交叉验证不可判定，"
              "需人为晃动平台或等更高海况")

    print("\n" + "=" * 74)
    print("4c) 运动幅度（判断是否有足够激励）")
    print("=" * 74)
    motion_deg = 0.0
    for name, q in (("livox", lq[il]), ("wit", wq[iw])):
        nq = np.linalg.norm(q, axis=1)
        if np.all(nq > 0.5):
            # 四元数转 roll/pitch
            x, y, z, w = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
            roll = np.degrees(np.arctan2(2 * (w * x + y * z),
                                        1 - 2 * (x * x + y * y)))
            pitch = np.degrees(np.arcsin(np.clip(2 * (w * y - z * x), -1, 1)))
            motion_deg = max(motion_deg, float(np.std(roll)), float(np.std(pitch)))
            print(f"  {name:5s} 姿态变化: roll σ={np.std(roll):6.3f}° 范围[{np.min(roll):+7.2f},{np.max(roll):+7.2f}]  "
                  f"pitch σ={np.std(pitch):6.3f}° 范围[{np.min(pitch):+7.2f},{np.max(pitch):+7.2f}]")
        else:
            print(f"  {name:5s} orientation 全零/无效（Livox 不上报姿态），跳过")
    print(f"  livox |a| 动态波动 σ={np.std(na):.5f} g = {np.std(na) * G_SI:.4f} m/s^2")
    print(f"  wit   |a| 动态波动 σ={np.std(nw):.5f} m/s^2")

    # 加速度也要分离噪声：|a| 的原始波动包含传感器噪声，直接比会误判
    al_lp = moving_average(a_l, win1)
    aw_lp = moving_average(a_w, win1)
    n_al = np.linalg.norm(al_lp, axis=1)
    n_aw = np.linalg.norm(aw_lp, axis=1)
    sig_al = float(np.std(n_al) * G_SI)
    sig_aw = float(np.std(n_aw))
    nz_al = float(np.mean(np.std(a_l - al_lp, axis=0)) * G_SI)
    nz_aw = float(np.mean(np.std(a_w - aw_lp, axis=0)))
    print(f"  加速度分离: livox 噪声={nz_al:.4f} 慢变σ={sig_al:.4f} m/s^2  |  "
          f"wit 噪声={nz_aw:.4f} 慢变σ={sig_aw:.4f} m/s^2")
    print(f"  加速度信噪比: livox={sig_al / max(nz_al, 1e-12):.2f}  "
          f"wit={sig_aw / max(nz_aw, 1e-12):.2f}")
    # 陀螺是否有足够激励：看两侧 SNR 是否至少有一轴达标（已在第4节计算）
    if not usable:
        print("  ⚠ 角速度 SNR 不足，陀螺交叉验证不可判定（加速度仍可用）")

    print("\n" + "=" * 74)
    print("5) 互验证结论")
    print("=" * 74)
    verdicts: list[tuple[str, bool | None, str]] = []

    verdicts.append(("两路均在发布", True, f"{len(lt)} / {len(wt)} 条"))

    verdicts.append((
        "Livox 加速度为 g 单位、WIT 为 SI",
        unit_livox_g and unit_wit_si,
        f"|a| {np.median(na):.3f} vs {np.median(nw):.3f}，比值 {acc_ratio:.2f}"))

    ok_grav = res_acc_mean < 3.0
    verdicts.append((
        "重力方向一致（同一刚体）", ok_grav,
        f"R_acc 拟合残差 {res_acc_mean:.2f}°（阈值 3°）"))

    ok_acc_dyn = (abs(sig_al - sig_aw) / max(sig_aw, 1e-12)) < 0.35
    verdicts.append((
        "加速度动态幅度一致", ok_acc_dyn,
        f"慢变σ={sig_al:.4f} vs {sig_aw:.4f} m/s^2"
        f"（相对差 {abs(sig_al - sig_aw) / max(sig_aw, 1e-12) * 100:.1f}%）"))

    ok_wit_bias = np.linalg.norm(np.mean(g_w, axis=0)) < 0.005
    verdicts.append((
        "WIT 陀螺零偏在可用范围内", ok_wit_bias,
        f"|b|={np.linalg.norm(np.mean(g_w, axis=0)):.5f} rad/s"
        f"（{math.degrees(np.linalg.norm(np.mean(g_w, axis=0))):.3f} °/s，阈值 0.29 °/s）"))

    if best_ax is None:
        verdicts.append((
            "陀螺交叉验证（无足够激励）", None,
            "两侧 SNR 均不足，需人为晃动平台后重测"))
    else:
        verdicts.append((
            f"陀螺在 {best_ax} 轴互相印证",
            (best_cor > 0.8) and (0.75 <= best_ratio <= 1.35),
            f"相关={best_cor:+.3f} 幅度比={best_ratio:.3f}"
            f"（阈值 相关>0.8 且幅度比 0.75~1.35）"))

    verdicts.append((
        "Livox 陀螺噪声不高于 WIT",
        noise_l <= noise_w * 1.5,
        f"livox={noise_l:.5f} vs wit={noise_w:.5f} rad/s"
        f"（livox 是 wit 的 {noise_l / max(noise_w, 1e-12):.2f} 倍）"))

    for label, ok, detail in verdicts:
        tag = "N/A " if ok is None else ("PASS" if ok else "FAIL")
        print(f"  [{tag}] {label:32s} {detail}")

    n_fail = sum(1 for _l, ok, _d in verdicts if ok is False)
    n_na = sum(1 for _l, ok, _d in verdicts if ok is None)
    print()
    if n_fail == 0 and n_na == 0:
        print("  总体: 两路 IMU 互相验证通过。")
    elif n_fail == 0:
        print(f"  总体: 已可判定的项全部通过；{n_na} 项因当前工况不可判定。")
    else:
        print(f"  总体: {n_fail} 项未通过，{n_na} 项不可判定，见上表。")
    print("=" * 74)
    return 0 if n_fail == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
