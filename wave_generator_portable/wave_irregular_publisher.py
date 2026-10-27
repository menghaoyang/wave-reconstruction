#!/usr/bin/env python3
import math
from typing import List, Tuple

import socket
import struct

import numpy as np
import rospy
import sensor_msgs.point_cloud2 as pc2
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Float32MultiArray, Float64MultiArray, MultiArrayDimension


def make_fields() -> List[PointField]:
    """创建 PointCloud2 消息的字段定义。

    ROS PointCloud2 消息需要明确声明每个字段的名称、偏移量、数据类型和计数。
    这里定义三个字段：
      - x: 空间 X 坐标，float32，偏移 0 字节
      - y: 空间 Y 坐标，float32，偏移 4 字节
      - z: 波面高度或点云 Z 坐标，float32，偏移 8 字节

    每个字段占据 4 字节，总点结构大小为 12 字节（3 × float32）。

    返回：
        包含三个 PointField 的列表
    """
    return [
        PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
    ]


def parse_components(raw_list) -> List[Tuple[float, float, float, float, float]]:
    """从 ROS 参数解析波浪分量列表。

    输入格式（YAML 参数服务器）：
      ~components:
        - [0.28, 156, 10.0, -28]         # [amp, wl, period, dir_deg]
        - [0.24, 125, 9.0, -35, 0.5]     # [amp, wl, period, dir_deg, phase0]

    每个分量至少需要 3 个值（amp, wl, period），
    方向默认为 0°，相位默认为 0 rad。

    返回：
        [(amp, wl, period, direction_deg, phase0), ...]
    """
    comps: List[Tuple[float, float, float, float, float]] = []
    for item in raw_list:
        if not isinstance(item, (list, tuple)):
            continue
        if len(item) < 3:
            continue
        amp = float(item[0])
        wl = float(item[1])
        period = float(item[2])
        direction_deg = float(item[3]) if len(item) >= 4 else 0.0
        phase0 = float(item[4]) if len(item) >= 5 else 0.0
        comps.append((amp, wl, period, direction_deg, phase0))
    return comps


def compute_time_domain_h13(
    components: List[Tuple[float, float, float, float, float]],
    window_sec: float,
    dt: float,
) -> float:
    """时域零上穿法计算有义波高 H1/3（真值）。

    原理：
      1. 用全部分量生成时域波面 eta(t)（时间跨度 >= 30s 或 8 倍最大周期）
      2. 找零上穿点（从负到正过零点），分割为单个波
      3. 每个波计算波高 H = eta_max - eta_min
      4. H1/3 = 最大的 1/3 个波高的均值

    这种方法不同于谱矩法 Hs = 4*sqrt(m0):
      - H1/3 是真实的时域统计量，更接近实测
      - 对规则波 H1/3 约等于波高
      - 程序同时发布两种值，可用于对比

    参数：
        components: 分量列表 [(amp, wl, period, dir_deg, phase0), ...]
        window_sec: 时间窗口长度 (秒)
        dt:         采样时间步长 (秒)

    返回：
        H1/3 (米)，若计算失败返回 NaN
    """
    comps = []
    max_period = 0.0
    for amp, _, period, _, phase0 in components:
        period = float(period)
        if period <= 1e-9:
            continue
        omega = 2.0 * math.pi / period
        comps.append((float(amp), omega, float(phase0)))
        max_period = max(max_period, period)

    if not comps:
        return float("nan")

    t_span = max(30.0, float(window_sec), 8.0 * max_period)
    dt = max(0.01, float(dt))
    n_samples = int(t_span / dt) + 1
    max_samples = 200000
    if n_samples > max_samples:
        dt = t_span / float(max_samples)
        n_samples = max_samples

    t = np.linspace(0.0, t_span, n_samples, endpoint=False, dtype=float)
    eta = np.zeros_like(t, dtype=float)
    for amp, omega, phase0 in comps:
        eta += amp * np.sin(-omega * t + phase0)

    cross = np.where((eta[:-1] < 0.0) & (eta[1:] >= 0.0))[0]
    if cross.size < 2:
        span = float(np.max(eta) - np.min(eta))
        return span if span > 0.0 else float("nan")

    wave_heights: List[float] = []
    for i in range(int(cross.size) - 1):
        start = int(cross[i]) + 1
        end = int(cross[i + 1]) + 1
        if end - start < 2:
            continue
        seg = eta[start : end + 1]
        h = float(np.max(seg) - np.min(seg))
        if np.isfinite(h) and h > 0.0:
            wave_heights.append(h)

    if not wave_heights:
        span = float(np.max(eta) - np.min(eta))
        return span if span > 0.0 else float("nan")

    hs_sorted = np.sort(np.asarray(wave_heights, dtype=float))[::-1]
    n_top = max(1, int(np.ceil(hs_sorted.size / 3.0)))
    return float(np.mean(hs_sorted[:n_top]))


def issc_spectrum(omega: float, hs: float, tp: float) -> float:
    """ISSC（改进 Pierson-Moskowitz）单边方差谱。

    S(omega) = (173·Hs²/T1⁴)·omega⁻⁵·exp(−691/(T1⁴·omega⁴))
    其中 T1 = Tp / 1.296

    参数：
        omega: 圆频率 (rad/s)
        hs:    有义波高 (m)
        tp:    谱峰周期 (s)

    返回：
        谱密度值 S(omega)
    """
    if omega <= 0.0:
        return 0.0
    T1 = tp / 1.296
    T1_4 = T1 ** 4
    return (173.0 * hs * hs / T1_4) * omega ** (-5) * math.exp(-691.0 / (T1_4 * omega ** 4))


def jonswap_spectrum(omega: float, hs: float, tp: float, gamma: float = 3.3) -> float:
    """JONSWAP 单边方差谱（未归一化）。

    S(omega) propto (1/omega⁵)·exp(-1.25·(omegap/omega)⁴)·gamma^r
    其中 r = exp(-(omega-omegap)²/(2·sigma²·omegap²))
    sigma = 0.07 (omega <= omegap), 0.09 (omega > omegap)

    返回未归一化的谱值，在 generate_jonswap_components 中
    通过缩放使积分等于 Hs²/16。

    参数：
        omega: 圆频率 (rad/s)
        hs:    有义波高 (m)
        tp:    谱峰周期 (s)
        gamma: 峰增强因子（默认 3.3）

    返回：
        未归一化谱密度值
    """
    if omega <= 0.0:
        return 0.0
    G = 9.81
    omega_p = 2.0 * math.pi / tp
    sigma = 0.07 if omega <= omega_p else 0.09
    r = math.exp(-((omega - omega_p) ** 2) / (2.0 * sigma ** 2 * omega_p ** 2))
    # α 由 Hs 校准：Hs²/16 = ∫S dω ≈ α·g²·I  →  α = Hs²/(16·g²·I)
    # I = ∫(1/ω⁵)·exp(−5/4·(ωp/ω)⁴) dω = (ωp⁴/5)·Γ(0) ... 使用归一化形式
    # 简化为：先计算未归一化的 S，然后在 generate_jonswap_components 中按 Hs 缩放
    return (1.0 / omega ** 5) * math.exp(-1.25 * (omega_p / omega) ** 4) * gamma ** r


def _equal_energy_omegas(
    spec_fn,
    omega_min: float,
    omega_max: float,
    n_comp: int,
    n_fine: int = 2000,
) -> Tuple[List[float], float]:
    """等能量（CDF逆变换）频率网格生成。

    将谱能量等分为 n_comp 份，返回每个频带的质心频率。
    频率分量在谱峰附近密集（能量大），在尾部稀疏（能量小），
    是工程波浪模拟器（WAFO, HOS-Ocean）的标准方法。

    步骤：
      1. 在 [omega_min, omega_max] 上 2000 点细网格计算谱值
      2. 梯形法累计 CDF
      3. 总能量等分为 n_comp 份
      4. 每份的质心频率 = 频带内能量加权平均

    参数：
        spec_fn: 谱函数 S(omega)
        omega_min: 最小频率
        omega_max: 最大频率
        n_comp:   目标分量数
        n_fine:   细网格点数（默认 2000）

    返回：
        omega_centroids: n_comp 个质心频率
        total_var:      细网格上的总方差 ∫S dω
    """
    # 细网格数值积分
    fine = np.linspace(omega_min, omega_max, n_fine + 1)
    d_fine = (omega_max - omega_min) / n_fine
    S_fine = np.array([spec_fn(o) for o in fine])
    # 梯形法累计能量 CDF
    cdf = np.zeros(n_fine + 1)
    for k in range(1, n_fine + 1):
        cdf[k] = cdf[k - 1] + 0.5 * (S_fine[k - 1] + S_fine[k]) * d_fine
    total_var = float(cdf[-1])
    if total_var <= 0.0:
        # 回退方案：均匀间隔
        d_omega = (omega_max - omega_min) / n_comp
        return [omega_min + (i + 0.5) * d_omega for i in range(n_comp)], 0.0
    # 按等能量百分位划分频带
    strip_energy = total_var / n_comp
    centroids: List[float] = []
    for i in range(n_comp):
        e_lo = i * strip_energy
        e_hi = (i + 1) * strip_energy
        # 在 CDF 上线性插值找到频带边界频率
        omega_lo = float(np.interp(e_lo, cdf, fine))
        omega_hi = float(np.interp(e_hi, cdf, fine))
        # 质心频率 = 频带内能量加权平均
        mask = (fine >= omega_lo) & (fine <= omega_hi)
        if mask.sum() < 2:
            centroids.append(0.5 * (omega_lo + omega_hi))
        else:
            w = S_fine[mask]
            centroids.append(float(np.average(fine[mask], weights=w + 1e-300)))
    return centroids, total_var



def generate_jonswap_components(
    hs: float,
    tp: float,
    dir_deg: float,
    n_comp: int,
    omega_min_f: float = 0.5,
    omega_max_f: float = 3.0,
    gamma: float = 3.3,
    seed: int = 42,
    equal_energy: bool = False,
    dir_spread_deg: float = 0.0,
    dir_n_sub: int = 3,
) -> List[Tuple[float, float, float, float, float]]:
    """将 JONSWAP 谱离散为 n_comp 个正弦分量。

    两种离散模式：
      - equal_energy=False（默认）：均匀 Δomega 间隔
        振幅 A_i = sqrt(2·S(omega_i)·Δomega)
        缩放后满足 ΣA_i²/2 = Hs²/16

      - equal_energy=True：等能量（CDF逆变换）离散
        每个分量携带相同波能量，振幅相等

    参数：
        hs:             有义波高 (m)
        tp:             谱峰周期 (s)
        dir_deg:        波向 (度)
        n_comp:         分量数
        omega_min_f:    最小频率因子 (×omegap)
        omega_max_f:    最大频率因子 (×omegap)
        gamma:          峰增强因子（默认 3.3）
        seed:           随机种子
        equal_energy:   是否使用等能量离散
        dir_spread_deg: 方向谱展宽（度，0=长峰）
        dir_n_sub:      每频率方向子波数（短峰波）

    返回：
        [(amp, wl, period, dir_deg, phase0), ...]
    """
    G = 9.81
    omega_p = 2.0 * math.pi / tp
    omega_min = omega_min_f * omega_p
    omega_max = omega_max_f * omega_p
    spec_fn = lambda o: jonswap_spectrum(o, hs, tp, gamma)
    rng = np.random.default_rng(seed)

    # v31.0: 短峰波方向分箱（与 ISSC 版一致）；spread=0 退化为长峰
    _delta = None
    if dir_spread_deg > 0.0:
        sigma = math.radians(dir_spread_deg)
        _d_grid = np.linspace(-3.0 * sigma, 3.0 * sigma, 2001)
        _d_pdf = np.exp(-0.5 * (_d_grid / sigma) ** 2)
        _d_cdf = np.concatenate([[0.0], np.cumsum(0.5 * (_d_pdf[1:] + _d_pdf[:-1])
                                                   * np.diff(_d_grid))])
        _d_cdf /= _d_cdf[-1]
        _lv = np.linspace(0.0, 1.0, dir_n_sub + 1)
        _delta = np.empty(dir_n_sub)
        for m in range(dir_n_sub):
            _seg = _d_grid[(_d_cdf >= _lv[m]) & (_d_cdf <= _lv[m + 1])]
            _delta[m] = float(_seg.mean()) if _seg.size else 0.0

    def _append_comp(comps, amp, wl, period):
        if _delta is None:
            comps.append((amp, wl, period, dir_deg, float(rng.uniform(0.0, 2.0 * math.pi))))
        else:
            amp_sub = amp / math.sqrt(dir_n_sub)
            for m in range(dir_n_sub):
                comps.append((amp_sub, wl, period,
                              dir_deg + math.degrees(_delta[m]),
                              float(rng.uniform(0.0, 2.0 * math.pi))))

    if equal_energy:
        # 等能量（CDF逆变换）离散
        omegas, total_var = _equal_energy_omegas(spec_fn, omega_min, omega_max, n_comp)
        target_var = hs ** 2 / 16.0
        scale = target_var / total_var if total_var > 0 else 1.0
        amp_common = float(math.sqrt(2.0 * total_var * scale / n_comp))
        comps: List[Tuple[float, float, float, float, float]] = []
        for i in range(n_comp):
            omega_i = omegas[i]
            period_i = float(2.0 * math.pi / omega_i)
            k_i = omega_i ** 2 / G
            wl_i = float(2.0 * math.pi / k_i)
            _append_comp(comps, amp_common, wl_i, period_i)
        return comps

    # 均匀 Δω 间隔（原始行为）
    d_omega = (omega_max - omega_min) / n_comp
    omegas = [omega_min + (i + 0.5) * d_omega for i in range(n_comp)]
    S_vals = [jonswap_spectrum(o, hs, tp, gamma) for o in omegas]
    total_var = sum(s * d_omega for s in S_vals)
    target_var = hs ** 2 / 16.0
    scale = target_var / total_var if total_var > 0 else 1.0
    comps: List[Tuple[float, float, float, float, float]] = []
    for i in range(n_comp):
        omega_i = omegas[i]
        amp_i = float(math.sqrt(max(0.0, 2.0 * S_vals[i] * scale * d_omega)))
        period_i = float(2.0 * math.pi / omega_i)
        k_i = omega_i ** 2 / G
        wl_i = float(2.0 * math.pi / k_i)
        _append_comp(comps, amp_i, wl_i, period_i)
    return comps


def generate_issc_components(
    hs: float,
    tp: float,
    dir_deg: float,
    n_comp: int,
    omega_min_f: float = 0.5,
    omega_max_f: float = 3.0,
    seed: int = 42,
    tp2: float = 0.0,
    frac2: float = 0.0,
    dir_spread_deg: float = 0.0,
    dir_n_sub: int = 3,
) -> List[Tuple[float, float, float, float, float]]:
    """将 ISSC 谱离散为 n_comp 个正弦分量（等能量法）。

    tp2>0 且 frac2>0 时生成双峰谱：(1-frac2)·S(ω;Hs,Tp1) + frac2·S(ω;Hs,Tp2)，
    两峰各带全 Hs 的 ISSC 形状、按 frac2 分配能量；等能量分箱自动把
    N 个分量分到两峰（峰2 约 round(frac2·N) 个）。总方差仍归一到 Hs²/16。

    使用 **CDF 逆变换** 实现等能量频率离散，每个分量携带相同能量。
    这是工程波浪模拟器（WAFO, HOS-Ocean）的标准方法，
    避免均匀 Δω 间隔时谱峰分量能量占比过高的问题。

    计算步骤：
      1. 在 [0.5ωp, 3.0ωp] 上 2000 点细网格计算 ISSC 谱值
      2. 梯形法累计 CDF 曲线
      3. 总能量等分为 n_comp 份
      4. 每份的质心频率作为该分量的频率
      5. 等振幅：A_i = √(2·E_total / n_comp)
      6. 深水色散：k = ω²/g, λ = 2π/k

    参数：
        hs:            有义波高 (m)
        tp:            谱峰周期 (s)
        dir_deg:       波向 (度)
        n_comp:        分量数
        omega_min_f:   最小频率因子 (×ωp)
        omega_max_f:   最大频率因子 (×ωp)
        seed:          随机种子（用于初始相位）

    返回：
        [(amp, wl, period, dir_deg, phase0), ...]
        与 parse_components() 返回格式兼容。
    """
    G = 9.81
    omega_p = 2.0 * math.pi / tp
    omega_min = omega_min_f * omega_p
    omega_max = omega_max_f * omega_p
    rng = np.random.default_rng(seed)
    if tp2 > 0.0 and frac2 > 0.0:
        spec_fn = lambda o: ((1.0 - frac2) * issc_spectrum(o, hs, tp)
                             + frac2 * issc_spectrum(o, hs, tp2))
    else:
        spec_fn = lambda o: issc_spectrum(o, hs, tp)
    omegas, total_var = _equal_energy_omegas(spec_fn, omega_min, omega_max, n_comp)
    target_var = hs ** 2 / 16.0
    scale = target_var / total_var if total_var > 0 else 1.0
    # 每个分量携带相同能量：E_i = (total_var * scale) / n_comp
    # 等振幅：A_i = sqrt(2 * E_i)
    amp_common = float(math.sqrt(2.0 * total_var * scale / n_comp))
    comps: List[Tuple[float, float, float, float, float]] = []
    # v31.0: 短峰波（方向谱离散化）——每频率能量均分 M 个方向子波（等能量
    # 方向分箱，D(θ)∝exp(-δ²/2σ²) 数值 CDF），θ_m=θ₀+δ_m，子波振幅
    # amp/√M（总能量不变）；spread=0 退化为长峰（单方向）
    if dir_spread_deg > 0.0:
        sigma = math.radians(dir_spread_deg)
        _d_grid = np.linspace(-3.0 * sigma, 3.0 * sigma, 2001)
        _d_pdf = np.exp(-0.5 * (_d_grid / sigma) ** 2)
        _d_cdf = np.concatenate([[0.0], np.cumsum(0.5 * (_d_pdf[1:] + _d_pdf[:-1])
                                                   * np.diff(_d_grid))])
        _d_cdf /= _d_cdf[-1]
        _lv = np.linspace(0.0, 1.0, dir_n_sub + 1)
        _delta = np.empty(dir_n_sub)
        for m in range(dir_n_sub):
            _seg = _d_grid[(_d_cdf >= _lv[m]) & (_d_cdf <= _lv[m + 1])]
            _delta[m] = float(_seg.mean()) if _seg.size else 0.0
        _amp_sub = amp_common / math.sqrt(dir_n_sub)
    for i in range(n_comp):
        omega_i = omegas[i]
        period_i = float(2.0 * math.pi / omega_i)
        k_i = omega_i ** 2 / G
        wl_i = float(2.0 * math.pi / k_i)
        if dir_spread_deg > 0.0:
            for m in range(dir_n_sub):
                phase0_m = float(rng.uniform(0.0, 2.0 * math.pi))
                comps.append((_amp_sub, wl_i, period_i,
                              dir_deg + math.degrees(_delta[m]), phase0_m))
        else:
            phase0_i = float(rng.uniform(0.0, 2.0 * math.pi))
            comps.append((amp_common, wl_i, period_i, dir_deg, phase0_i))
    return comps
  



def tp_from_auto(tp_auto: bool, hs: float, manual_tp: float) -> float:
    """谱峰周期 Tp 选择：tp_auto=True → Tp=5.1·sqrt(Hs)；False → manual_tp。

    统一应用于 ISSC 与 JONSWAP 两个谱（各传各自的 Hs），替代固定的
    issc_tp/jonswap_tp。Tp=5.1·sqrt(Hs) 是经验关系（PM 谱 Tp≈5.1·sqrt(Hs)），
    让大周期高海况（如 Hs=4→Tp=10.2s）不再被固定 5.5s 截断。

    参数：
        tp_auto:   是否用自动公式
        hs:        该谱的有义波高（m）
        manual_tp: tp_auto=False 时用的手动 Tp（向后兼容）

    返回：
        Tp（s）
    """
    return 5.1 * math.sqrt(hs) if tp_auto else manual_tp


def _serialize_cloud_to_udp(cloud, target_ip, target_port, frame_seq, sock):
    """Serialize PointCloud2 to binary frame and send via UDP chunks.

    Wire format:
      Header (28 bytes): 5×uint32 + 2×uint32 = magic, frame_seq, total_chunks,
                          chunk_idx, n_points, stamp_sec, stamp_nsec
      Data (<= 1372 bytes): float32 array slice [x1,y1,z1, x2,y2,z2, ...]

    frame_seq is a monotonically increasing frame index (not to be confused
    with ROS header.frame_id).

    Note: Header bumped from 24→28 bytes to carry nanosecond-precision
    timestamps. Without sub-second resolution the CMA-ES evaluator's
    omega*(t-t_latest) phase calculation accumulates ~1.7 rad/s error,
    preventing optimization convergence.
    """
    points = np.asarray(
        list(pc2.read_points(cloud, field_names=("x", "y", "z"))),
        dtype=np.float32,
    )
    n_points = len(points)

    # Empty point cloud: skip sending (receiver won't see this frame at all).
    if n_points == 0:
        return

    data = points.tobytes()  # n_points * 12 bytes

    # Wire chunk sizing: 1500 (Ethernet MTU) - 20 (IP) - 8 (UDP) - 28 (custom
    # header) - 72 (safety margin) = 1372 bytes of raw point data per datagram.
    chunk_data_max = 1372
    n_per_chunk = (chunk_data_max // 12) * 12  # align to 12-byte boundary
    chunks = [data[i:i + n_per_chunk] for i in range(0, len(data), n_per_chunk)]
    total_chunks = len(chunks)

    stamp = cloud.header.stamp
    stamp_sec = stamp.secs
    stamp_nsec = stamp.nsecs

    for idx, chunk in enumerate(chunks):
        header = struct.pack(
            "<5I I I",
            0x4C49564F,    # magic "LIVO"
            frame_seq,
            total_chunks,
            idx,
            n_points,
            stamp_sec,
            stamp_nsec,
        )
        try:
            sock.sendto(header + chunk, (target_ip, target_port))
        except (socket.error, OSError) as exc:
            rospy.logwarn_throttle(
                10.0, "[udp] sendto failed (frame %d, chunk %d/%d): %s",
                frame_seq, idx + 1, total_chunks, exc,
            )



def main() -> None:
    """ROS 不规则波点云生成节点主函数。

    生成模拟的不规则波面点云数据，模拟 Livox 激光雷达对水面的扫描。
    支持 ISSC 谱 / JONSWAP 谱 / 手动定义三种波浪生成方式，
    以及规则网格 / 随机 / 高斯 / 混合四种空间采样模式。

    发布话题（5个）：
      - /livox/lidar (PointCloud2): 模拟点云
      - /wave/params_gen (Float64MultiArray): 各分量真值参数
      - /wave/summary_gen (Float32MultiArray): Hs/Tp/Dir 统计量
      - /wave/summary_gen_h13 (Float32MultiArray): 时域 H1/3 真值
      - /wave/rot_angles (Float32MultiArray): 旋转角

    每帧处理流程：
      1. 采样空间点（网格/随机/高斯/混合）
      2. 计算波面和斜率
      3. 背波面剔除（模拟 LiDAR 可见性）
      4. 旋转扰动（模拟平台运动）
      5. 发布所有话题
    """
    rospy.init_node("wave_irregular_publisher")

    # ── 发布设置：话题、坐标系、频率 ──
    topic = rospy.get_param("~topic", "/livox/lidar")
    frame_id = rospy.get_param("~frame_id", "livox_frame")
    rate_hz = float(rospy.get_param("~rate", 10.0))

    # ── 空间范围与采样方式 ──
    length_x = float(rospy.get_param("~length_x", 200.0))
    # v27.4: 点云 x 起点（默认 0 向后兼容；延伸实验用负值如 -50 使域为 [-50, length_x+x_offset)）
    x_offset = float(rospy.get_param("~x_offset", 0.0))
    width_y = float(rospy.get_param("~width_y", 30.0))
    dx = float(rospy.get_param("~dx", 0.25))
    dy = float(rospy.get_param("~dy", 0.25))
    random_sampling = bool(rospy.get_param("~random_sampling", False))
    n_points = int(rospy.get_param("~n_points", 20000))
    sample_seed = int(rospy.get_param("~sample_seed", 42))
    sampling_mode = str(rospy.get_param("~sampling_mode", "gaussian"))
    gaussian_center = rospy.get_param("~gaussian_center", [x_offset + length_x * 0.6, 0.0])
    gaussian_std = rospy.get_param("~gaussian_std", [length_x * 0.15, width_y * 0.2])
    mixture_ratio = float(rospy.get_param("~mixture_ratio", 0.7))
    gaussian_truncate = bool(rospy.get_param("~gaussian_truncate", True))
    resample_each_frame = bool(rospy.get_param("~resample_each_frame", False))
    zero_density_holes_enable = bool(rospy.get_param("~zero_density_holes_enable", False))
    zero_density_hole_count_range = rospy.get_param("~zero_density_hole_count_range", [1, 4])
    zero_density_hole_radius_range = rospy.get_param("~zero_density_hole_radius_range", [3.0, 8.0])
    zero_density_hole_seed = int(rospy.get_param("~zero_density_hole_seed", 2026))
    rot_enable = bool(rospy.get_param("~rot_enable", True))
    rot_topic = rospy.get_param("~rot_topic", "/wave/rot_angles")
    rot_max_deg = rospy.get_param("~rot_max_deg", [5.0, 5.0, 8.0])
    rot_seed = int(rospy.get_param("~rot_seed", 7))
    rot_each_frame = bool(rospy.get_param("~rot_each_frame", False))

    # ── 背波面参数 ──
    # 控制波面背对 LiDAR 部分的可见性模拟。
    # 实际场景中，LiDAR 只能看到面向传感器的波面，
    # 背波面信号极弱。有三种模式：
    #   启用 + threshold=0: 按 cosθ < 0 判定
    #   启用 + threshold>0: 更宽松（更多点被认定为背波）
    #   禁用: 所有点正常发布
    backface_enable = bool(rospy.get_param("~backface_enable", True))
    # 背波点保留密度（0~1）：默认低密度 15%
    backface_density = float(rospy.get_param("~backface_density", 0.15))
    backface_cos_threshold = float(rospy.get_param("~backface_cos_threshold", 0.0))
    # LiDAR 安装位置（x, y, z），用于计算视线向量
    lidar_origin = rospy.get_param("~lidar_origin", [0.0, 0.0, 2.0])
    params_topic = rospy.get_param("~params_topic", "/wave/params_gen")
    summary_topic = rospy.get_param("~summary_topic", "/wave/summary_gen")
    h13_topic = rospy.get_param("~h13_topic", "/wave/summary_gen_h13")
    h13_window_sec = float(rospy.get_param("~h13_window_sec", 600.0))
    h13_dt = float(rospy.get_param("~h13_dt", 0.05))

    # ISSC 谱分量生成参数（issc_enable=True 时忽略 ~components，向后兼容）
    issc_enable = bool(rospy.get_param("~issc_enable", True))
    issc_hs = float(rospy.get_param("~issc_hs", 0.47))
    tp_auto = bool(rospy.get_param("~tp_auto", True))  # Tp=5.1·sqrt(Hs) 自动（应用所有谱）
    issc_tp = tp_from_auto(tp_auto, issc_hs, float(rospy.get_param("~issc_tp", 5.5)))
    if tp_auto:
        rospy.loginfo("[TP_AUTO] ISSC Tp=5.1·sqrt(%.2f)=%.2fs", issc_hs, issc_tp)
    issc_dir_deg = float(rospy.get_param("~issc_dir_deg", 0.0))
    # v31.0: 短峰波方向谱宽度（度，0=长峰）；每频率 dir_n_sub 个方向子波
    dir_spread_deg = float(rospy.get_param("~dir_spread_deg", 0.0))
    dir_n_sub = int(rospy.get_param("~dir_n_sub", 3))
    issc_n_components = int(rospy.get_param("~issc_n_components", 10))
    issc_omega_min_factor = float(rospy.get_param("~issc_omega_min_factor", 0.5))
    issc_omega_max_factor = float(rospy.get_param("~issc_omega_max_factor", 3.0))
    issc_phase_seed = int(rospy.get_param("~issc_phase_seed", 42))
    # 双峰谱（v27）：第二峰 Tp2=tp_ratio·Tp1（ωp2=ωp1/tp_ratio，需落在 fitter 搜索带
    # [0.5ωp,3ωp] 内 → tp_ratio≤2.0），能量占比 frac2；默认关闭=单峰向后兼容
    issc_bimodal_enable = bool(rospy.get_param("~issc_bimodal_enable", False))
    issc_bimodal_frac = float(rospy.get_param("~issc_bimodal_frac", 0.3))
    issc_bimodal_tp_ratio = float(rospy.get_param("~issc_bimodal_tp_ratio", 1.6))

    # ── 连续变化海况调度（v20）──
    # sea_state_schedule: 逗号分隔的 Hs 列表，如 "0.5,1.0,2.0,3.0,4.0"
    # 为空时退回单海况模式（兼容旧实验）
    sea_state_schedule_str = str(rospy.get_param("~sea_state_schedule", ""))
    sea_state_duration = float(rospy.get_param("~sea_state_duration", 900.0))
    transition_duration = float(rospy.get_param("~transition_duration", 60.0))
    sea_state_hs_list: List[float] = []
    if sea_state_schedule_str:
        sea_state_hs_list = [float(x) for x in sea_state_schedule_str.split(",")]
    # v29.3: 段级浪向调度（与 hs_list 等长；空则全程用 issc_dir_deg）
    _dir_list_str = str(rospy.get_param("~sea_state_dir_list", "")).strip()
    sea_state_dir_list = ([float(x) for x in _dir_list_str.split(",")]
                          if _dir_list_str else None)
    if sea_state_dir_list is not None and len(sea_state_dir_list) != len(sea_state_hs_list):
        rospy.logwarn("[SEA_STATE] sea_state_dir_list 长度 %d != hs_list %d，忽略段级浪向",
                      len(sea_state_dir_list), len(sea_state_hs_list))
        sea_state_dir_list = None
    elif sea_state_dir_list is not None:
        # v29.3: 首段初始即用段级浪向（否则首段沿用全局 issc_dir_deg，切换机制只在段间生效）
        issc_dir_deg = sea_state_dir_list[0]
        rospy.loginfo("[SEA_STATE] 段级浪向生效：首段 dir=%.1f deg（共 %d 段）",
                      sea_state_dir_list[0], len(sea_state_dir_list))
        rospy.loginfo("[SEA_STATE] 连续海况调度: %s, 每海况 %.0fs, 过渡 %.0fs",
                      sea_state_schedule_str, sea_state_duration, transition_duration)

    # --- UDP point cloud output（第一路，目标 B 机）---
    udp_enable = bool(rospy.get_param("~udp_enable", False))
    udp_target_ip = str(rospy.get_param("~udp_target_ip", "192.168.1.100"))
    udp_target_port = int(rospy.get_param("~udp_target_port", 5000))

    # --- UDP 第二路（目标 C 机）：独立波场，与第一路互不相同 ---
    # 用途：A 机同时向 B/C 两台重建端发送两份不同的点云。
    # 第二路继承第一路的谱型（ISSC/JONSWAP/双峰）与波场几何，仅可覆盖
    # Hs / 浪向 / 相位种子 / 点数 / 海况调度。相位种子不同 → 不同的波面实现。
    udp2_enable = bool(rospy.get_param("~udp2_enable", False))
    udp2_target_ip = str(rospy.get_param("~udp2_target_ip", ""))
    udp2_target_port = int(rospy.get_param("~udp2_target_port", 5000))
    udp2_params_port = int(rospy.get_param("~udp2_params_port", 5001))
    udp2_n_points = int(rospy.get_param("~udp2_n_points", n_points))
    udp2_hs = float(rospy.get_param("~udp2_hs", issc_hs))
    udp2_dir_deg = float(rospy.get_param("~udp2_dir_deg", issc_dir_deg))
    udp2_phase_seed = int(rospy.get_param("~udp2_phase_seed", 1337))
    udp2_schedule_str = str(rospy.get_param("~udp2_sea_state_schedule", "")).strip()
    udp2_hs_list: List[float] = ([float(x) for x in udp2_schedule_str.split(",")]
                                 if udp2_schedule_str else [])
    _udp2_dir_str = str(rospy.get_param("~udp2_sea_state_dir_list", "")).strip()
    udp2_dir_list = ([float(x) for x in _udp2_dir_str.split(",")]
                     if _udp2_dir_str else None)
    if udp2_dir_list is not None and len(udp2_dir_list) != len(udp2_hs_list):
        rospy.logwarn("[UDP2] sea_state_dir_list 长度 %d != hs_list %d，忽略段级浪向",
                      len(udp2_dir_list), len(udp2_hs_list))
        udp2_dir_list = None
    udp2_sea_state_duration = float(rospy.get_param("~udp2_sea_state_duration", sea_state_duration))
    udp2_transition_duration = float(rospy.get_param("~udp2_transition_duration", transition_duration))
    if udp2_enable and not udp2_target_ip:
        rospy.logerr("[UDP2] udp2_enable=true 但 udp2_target_ip 为空，已禁用第二路")
        udp2_enable = False

    # JONSWAP 谱参数（jonswap_enable=True 时优先级高于 issc_enable）
    jonswap_enable = bool(rospy.get_param("~jonswap_enable", False))
    jonswap_hs = float(rospy.get_param("~jonswap_hs", issc_hs))
    jonswap_tp = tp_from_auto(tp_auto, jonswap_hs, float(rospy.get_param("~jonswap_tp", issc_tp)))
    if tp_auto:
        rospy.loginfo("[TP_AUTO] JONSWAP Tp=5.1·sqrt(%.2f)=%.2fs", jonswap_hs, jonswap_tp)
    jonswap_dir_deg = float(rospy.get_param("~jonswap_dir_deg", issc_dir_deg))
    jonswap_n_components = int(rospy.get_param("~jonswap_n_components", issc_n_components))
    jonswap_gamma = float(rospy.get_param("~jonswap_gamma", 3.3))
    jonswap_omega_min_f = float(rospy.get_param("~jonswap_omega_min_factor", 0.5))
    jonswap_omega_max_f = float(rospy.get_param("~jonswap_omega_max_factor", 3.0))
    jonswap_phase_seed = int(rospy.get_param("~jonswap_phase_seed", 42))
    jonswap_equal_energy = bool(rospy.get_param("~jonswap_equal_energy", False))

    # 波分量参数：振幅、波长、周期、方向（度）、初始相位
    raw_components = rospy.get_param(
        "~components",
        [
            # [0.10, 47, 5.5, -6],
            # [0.08, 39, 5.0, 8],
            # [0.07, 30, 4.4, 3],
            # [0.06, 58, 6.1, -12],
            # [0.05, 70, 6.7, 10],
            # [0.18, 100, 8.0, 18],
            # [0.15, 81, 7.2, 25],
            # [0.13, 125, 9.0, 12],
            # [0.11, 156, 10.0, 30],
            # [0.10, 64, 6.4, 5],
            # [0.09, 196, 11.2, 22],
            [0.28, 156, 10.0, -28],
            [0.24, 125, 9.0, -35],
            [0.22, 196, 11.2, -20],
            [0.18, 225, 12.0, -40],
            [0.16, 100, 8.0, -15],
            [0.14, 64, 6.4, -5],
        ],
    )
    components = parse_components(raw_components)
    if not components and not issc_enable:
        rospy.logerr("No valid components provided; nothing to publish")
        return

    # ── 波浪分量生成优先级：JONSWAP > ISSC > 手动定义 ──
    # JONSWAP 启用时覆盖 ~components 参数
    if jonswap_enable:
        components = generate_jonswap_components(
            jonswap_hs, jonswap_tp, jonswap_dir_deg,
            jonswap_n_components, jonswap_omega_min_f, jonswap_omega_max_f,
            jonswap_gamma, jonswap_phase_seed,
            equal_energy=jonswap_equal_energy,
            dir_spread_deg=dir_spread_deg, dir_n_sub=dir_n_sub,
        )
        rospy.loginfo(
            "[JONSWAP] Hs=%.3f m  Tp=%.2f s  dir=%.1f deg  N=%d  gamma=%.1f  seed=%d  %s",
            jonswap_hs, jonswap_tp, jonswap_dir_deg, jonswap_n_components,
            jonswap_gamma, jonswap_phase_seed,
            "(equal-energy sampling)" if jonswap_equal_energy else "(uniform Δω)",
        )
        if not components:
            rospy.logerr("[JONSWAP] Component generation failed; nothing to publish")
            return
    elif issc_enable:
        _bi_tp2 = issc_tp * issc_bimodal_tp_ratio if issc_bimodal_enable else 0.0
        _bi_f2 = issc_bimodal_frac if issc_bimodal_enable else 0.0
        components = generate_issc_components(
            issc_hs, issc_tp, issc_dir_deg,
            issc_n_components, issc_omega_min_factor, issc_omega_max_factor,
            issc_phase_seed, tp2=_bi_tp2, frac2=_bi_f2,
            dir_spread_deg=dir_spread_deg, dir_n_sub=dir_n_sub,
        )
        rospy.loginfo(
            "[ISSC] Hs=%.3f m  Tp=%.2f s  dir=%.1f deg  N=%d  seed=%d  (equal-energy sampling)%s",
            issc_hs, issc_tp, issc_dir_deg, issc_n_components, issc_phase_seed,
            f"  [BIMODAL] Tp2={_bi_tp2:.2f}s frac2={_bi_f2:.2f}" if _bi_tp2 > 0 else "",
        )
        if not components:
            rospy.logerr("[ISSC] Component generation failed; nothing to publish")
            return

    # 初始相位配置：可固定或随机
    phase_random = bool(rospy.get_param("~phase_random", False))
    phase_seed = int(rospy.get_param("~phase_seed", 1))
    rng = np.random.default_rng(phase_seed)
    comps_proc = []
    comps_pub = []
    # 将波长/周期转换为波数 k 与角频率 omega，同时确定传播方向和初始相位
    for amp, wl, period, direction_deg, phase0 in components:
        if phase_random:
            phase0 = float(rng.uniform(0.0, 2.0 * math.pi))
        k = 2.0 * math.pi / max(wl, 1e-9)
        omega = 2.0 * math.pi / max(period, 1e-9)
        theta = math.radians(direction_deg)
        comps_proc.append((amp, k, omega, theta, phase0))
        comps_pub.append((amp, wl, period, direction_deg, phase0))

    # ── 第二路波分量（独立波场，仅 UDP 输出）──
    def _make_comps2(hs_val: float, dir_val: float) -> Tuple[List[tuple], List[tuple]]:
        """按第一路的谱型/几何生成第二路分量，仅 Hs / 浪向 / 相位种子不同。"""
        tp_val = tp_from_auto(tp_auto, hs_val, float(rospy.get_param("~issc_tp", 5.5)))
        if jonswap_enable:
            jtp_val = tp_from_auto(tp_auto, hs_val, float(rospy.get_param("~jonswap_tp", issc_tp)))
            raw = generate_jonswap_components(
                hs_val, jtp_val, dir_val,
                jonswap_n_components, jonswap_omega_min_f, jonswap_omega_max_f,
                jonswap_gamma, udp2_phase_seed,
                equal_energy=jonswap_equal_energy,
                dir_spread_deg=dir_spread_deg, dir_n_sub=dir_n_sub,
            )
        elif issc_enable:
            _bi_tp2 = tp_val * issc_bimodal_tp_ratio if issc_bimodal_enable else 0.0
            _bi_f2 = issc_bimodal_frac if issc_bimodal_enable else 0.0
            raw = generate_issc_components(
                hs_val, tp_val, dir_val,
                issc_n_components, issc_omega_min_factor, issc_omega_max_factor,
                udp2_phase_seed, tp2=_bi_tp2, frac2=_bi_f2,
                dir_spread_deg=dir_spread_deg, dir_n_sub=dir_n_sub,
            )
        else:
            raw = None
        proc_out: List[tuple] = []
        pub_out: List[tuple] = []
        for amp, wl, period, direction_deg, phase0 in (raw or []):
            _k = 2.0 * math.pi / max(wl, 1e-9)
            _om = 2.0 * math.pi / max(period, 1e-9)
            proc_out.append((amp, _k, _om, math.radians(direction_deg), phase0))
            pub_out.append((amp, wl, period, direction_deg, phase0))
        return proc_out, pub_out

    comps2_proc: List[tuple] = []
    comps2_pub: List[tuple] = []
    _udp2_cur_hs = udp2_hs
    _udp2_cur_dir = udp2_dir_deg
    _udp2_t0 = 0.0  # 第二路海况调度起始时间戳（主循环内惰性设置）
    if udp2_enable:
        _hs2_init = udp2_hs_list[0] if udp2_hs_list else udp2_hs
        _dir2_init = udp2_dir_list[0] if udp2_dir_list else udp2_dir_deg
        comps2_proc, comps2_pub = _make_comps2(_hs2_init, _dir2_init)
        _udp2_cur_hs, _udp2_cur_dir = _hs2_init, _dir2_init
        if not comps2_proc:
            rospy.logerr("[UDP2] 波分量生成失败，已禁用第二路")
            udp2_enable = False
        else:
            rospy.loginfo(
                "[UDP2] 独立波场启用 -> %s:%d (点云) / %d (参数)；"
                "Hs=%.3f dir=%.1f seed=%d n_points=%d 分量=%d",
                udp2_target_ip, udp2_target_port, udp2_params_port,
                _hs2_init, _dir2_init, udp2_phase_seed, udp2_n_points, len(comps2_pub))

    # ── 生成端统计量计算 ──
    # 这些统计量由真值参数直接计算，代表波浪场的理论特征。
    # 计算方法：
    #   - 每个分量的能量 E_j = 0.5 * A_j²
    #   - 零阶矩 m0 = ΣE_j（总波能量）
    #   - 谱矩法有义波高 Hs = 4·√m₀（与理论定义一致）
    #   - 谱峰周期 Tp = 能量最大的分量的周期
    #   - 平均浪向 = 能量加权的矢量平均方向
    # 此外还计算时域 H1/3（零上穿法），与谱矩法形成对比。
    energies = [0.5 * float(amp) ** 2 for amp, _, _, _, _ in comps_pub]
    m0 = float(np.sum(energies)) if energies else 0.0
    hs_gen = 4.0 * math.sqrt(m0)
    hs_h13_gen = compute_time_domain_h13(comps_pub, h13_window_sec, h13_dt)
    if not np.isfinite(hs_h13_gen):
        hs_h13_gen = hs_gen
    if energies:
        idx_peak = int(np.argmax(np.array(energies, dtype=np.float32)))
        tp_gen = float(comps_pub[idx_peak][2])
        dirs_deg = [float(comp[3]) for comp in comps_pub]
        dirs_rad = np.deg2rad(np.array(dirs_deg, dtype=np.float32))
        w = np.array(energies, dtype=np.float32)
        c = float(np.sum(w * np.cos(dirs_rad)))
        s = float(np.sum(w * np.sin(dirs_rad)))
        dir_mean_gen = math.degrees(math.atan2(s, c)) if (c != 0.0 or s != 0.0) else 0.0
    else:
        tp_gen = 0.0
        dir_mean_gen = 0.0

    # ── 连续海况调度：波分量动态重新生成（v20）──
    # 当 sea_state_hs_list 非空时，主循环内根据时间动态切换 Hs/Tp，
    # 重新生成 ISSC 波分量并更新 comps_proc/comps_pub/统计量。
    _sea_state_active = len(sea_state_hs_list) >= 2
    _sea_state_t0 = 0.0  # 启动时间戳，主循环内设置
    _current_hs_target = issc_hs  # 当前目标 Hs（用于变化检测）
    _current_dir_target = -999.0  # v29.6: 同 Hs 仅变浪向的段切换检测哨兵

    def _regenerate_comps_for_hs(hs_val: float, dir_val: float = None):
        """根据新 Hs 重新生成 ISSC 波分量，更新 comps_proc/comps_pub/统计量。

        使用固定 issc_phase_seed 确保频率采样位置一致（仅振幅和频率范围变化），
        避免相位跳变。comps_proc/comps_pub/hs_gen/tp_gen 等变量在闭包中外引用。
        v29.3: dir_val 非空时该段用段级浪向（None=沿用全局 issc_dir_deg）。
        """
        nonlocal comps_proc, comps_pub, hs_gen, tp_gen, dir_mean_gen, hs_h13_gen, issc_dir_deg, jonswap_dir_deg
        if dir_val is not None:
            issc_dir_deg = dir_val
            jonswap_dir_deg = dir_val
        tp_val = tp_from_auto(tp_auto, hs_val, float(rospy.get_param("~issc_tp", 5.5)))
        # v27.5: JONSWAP 模式下换段 regenerate 同谱形（原硬编码 ISSC 会静默切谱）
        if jonswap_enable:
            new_components = generate_jonswap_components(
                hs_val, tp_val, jonswap_dir_deg,
                issc_n_components, issc_omega_min_factor, issc_omega_max_factor,
                jonswap_gamma, issc_phase_seed,
                equal_energy=jonswap_equal_energy,
                dir_spread_deg=dir_spread_deg, dir_n_sub=dir_n_sub,
            )
        else:
            _bi_tp2 = tp_val * issc_bimodal_tp_ratio if issc_bimodal_enable else 0.0
            _bi_f2 = issc_bimodal_frac if issc_bimodal_enable else 0.0
            new_components = generate_issc_components(
                hs_val, tp_val, issc_dir_deg,
                issc_n_components, issc_omega_min_factor, issc_omega_max_factor,
                issc_phase_seed, tp2=_bi_tp2, frac2=_bi_f2,
                dir_spread_deg=dir_spread_deg, dir_n_sub=dir_n_sub,
            )
            rospy.loginfo("[SEA_STATE] 短峰波: spread=±%.0f° M=%d 总分量=%d",
                          dir_spread_deg, dir_n_sub,
                          len(new_components) if new_components else 0)
        if not new_components:
            rospy.logwarn("[SEA_STATE] 波分量重新生成失败，保持旧分量")
            return
        new_proc = []
        new_pub = []
        for amp, wl, period, direction_deg, phase0 in new_components:
            k = 2.0 * math.pi / max(wl, 1e-9)
            omega = 2.0 * math.pi / max(period, 1e-9)
            theta = math.radians(direction_deg)
            new_proc.append((amp, k, omega, theta, phase0))
            new_pub.append((amp, wl, period, direction_deg, phase0))
        comps_proc[:] = new_proc
        comps_pub[:] = new_pub
        # 更新统计量
        energies_new = [0.5 * float(amp) ** 2 for amp, _, _, _, _ in new_pub]
        m0_new = float(np.sum(energies_new)) if energies_new else 0.0
        hs_gen = 4.0 * math.sqrt(m0_new)
        if energies_new:
            idx_peak_new = int(np.argmax(np.array(energies_new, dtype=np.float32)))
            tp_gen = float(new_pub[idx_peak_new][2])
            # 段级浪向切换后同步更新能量加权平均浪向真值（否则 summary_gen 的 dir 冻结在初始值）
            dirs_rad_new = np.deg2rad(np.array([float(c[3]) for c in new_pub], dtype=np.float32))
            w_new = np.array(energies_new, dtype=np.float32)
            c_new = float(np.sum(w_new * np.cos(dirs_rad_new)))
            s_new = float(np.sum(w_new * np.sin(dirs_rad_new)))
            dir_mean_gen = math.degrees(math.atan2(s_new, c_new)) if (c_new != 0.0 or s_new != 0.0) else 0.0
        rospy.loginfo("[SEA_STATE] 波分量已更新: Hs=%.3f Tp=%.2f N=%d", hs_val, tp_val, len(new_proc))

    def _hs_at(hs_list, dur, trans, fallback_hs, t_elapsed):
        """通用海况调度：返回 (hs, phase_str)。供第二路独立复用，逻辑与主路一致。

        hs_list 长度 < 2 时视为静态海况，返回 fallback_hs。
        """
        n_states = len(hs_list)
        if n_states < 2:
            return fallback_hs, "single"
        cycle_dur = dur + trans
        total_dur = n_states * dur + (n_states - 1) * trans
        if t_elapsed >= total_dur:
            return hs_list[-1], "final"
        idx = int(t_elapsed // cycle_dur)
        if idx >= n_states:
            return hs_list[-1], "final"
        tic = t_elapsed - idx * cycle_dur
        if tic < dur:
            return hs_list[idx], f"state_{idx}"
        if idx + 1 >= n_states:
            return hs_list[idx], f"state_{idx}"
        alpha = (tic - dur) / trans
        return (hs_list[idx] * (1.0 - alpha) + hs_list[idx + 1] * alpha,
                f"transition_{idx}_{idx + 1}")

    def _compute_current_hs(t_elapsed: float):
        """根据运行时间计算当前 Hs（含过渡期线性插值）。

        返回 (hs, phase_str)，phase_str 如 "state_0"/"transition_0_1"/"final"。
        """
        n_states = len(sea_state_hs_list)
        if n_states < 2:
            return issc_hs, "single"
        cycle_dur = sea_state_duration + transition_duration
        total_dur = n_states * sea_state_duration + (n_states - 1) * transition_duration
        if t_elapsed >= total_dur:
            return sea_state_hs_list[-1], "final"
        state_idx = int(t_elapsed // cycle_dur)
        if state_idx >= n_states:
            return sea_state_hs_list[-1], "final"
        time_in_cycle = t_elapsed - state_idx * cycle_dur
        if time_in_cycle < sea_state_duration:
            return sea_state_hs_list[state_idx], f"state_{state_idx}"
        # 过渡期
        if state_idx + 1 >= n_states:
            return sea_state_hs_list[state_idx], f"state_{state_idx}"
        alpha = (time_in_cycle - sea_state_duration) / transition_duration
        hs_old = sea_state_hs_list[state_idx]
        hs_new = sea_state_hs_list[state_idx + 1]
        hs_interp = hs_old * (1.0 - alpha) + hs_new * alpha
        return hs_interp, f"transition_{state_idx}_{state_idx + 1}"

    def _sample_uniform(rng: np.random.Generator, n: int) -> Tuple[np.ndarray, np.ndarray]:
        """均匀随机采样：在矩形区域内均匀分布 n 个点。"""
        xs = rng.uniform(x_offset, x_offset + length_x, n).astype(np.float32)
        ys = rng.uniform(-width_y / 2.0, width_y / 2.0, n).astype(np.float32)
        return xs, ys

    def _sample_gaussian(rng: np.random.Generator, n: int) -> Tuple[np.ndarray, np.ndarray]:
        """高斯采样：以 gaussian_center 为中心，gaussian_std 为标准差。

        两种模式：
          - gaussian_truncate=True（默认）：拒绝采样，只保留矩形区域内的点
            直到收集够 n 个有效点
          - gaussian_truncate=False：全采样后裁剪到矩形边界

        这种密度分布模拟了 LiDAR 点云在近处密集、远处稀疏的特性。
        """
        cx, cy = float(gaussian_center[0]), float(gaussian_center[1])
        sx, sy = float(gaussian_std[0]), float(gaussian_std[1])
        if sx <= 1e-6:
            sx = max(1e-6, 0.1 * length_x)
        if sy <= 1e-6:
            sy = max(1e-6, 0.1 * width_y)
        if not gaussian_truncate:
            xs = rng.normal(cx, sx, n).astype(np.float32)
            ys = rng.normal(cy, sy, n).astype(np.float32)
            xs = np.clip(xs, x_offset, x_offset + length_x)
            ys = np.clip(ys, -width_y / 2.0, width_y / 2.0)
            return xs, ys
        xs_list: List[np.ndarray] = []
        ys_list: List[np.ndarray] = []
        total = 0
        while total < n:
            m = max(32, int((n - total) * 1.6))
            xs = rng.normal(cx, sx, m).astype(np.float32)
            ys = rng.normal(cy, sy, m).astype(np.float32)
            mask = (
                (xs >= x_offset)
                & (xs <= x_offset + length_x)
                & (ys >= -width_y / 2.0)
                & (ys <= width_y / 2.0)
            )
            if np.any(mask):
                xs_list.append(xs[mask])
                ys_list.append(ys[mask])
                total = int(np.sum([arr.size for arr in xs_list]))
        xs_out = np.concatenate(xs_list)[:n]
        ys_out = np.concatenate(ys_list)[:n]
        return xs_out.astype(np.float32), ys_out.astype(np.float32)

    def _sample_points(rng: np.random.Generator, n: int) -> Tuple[np.ndarray, np.ndarray]:
        """采样点调度器：根据 sampling_mode 选择采样策略。

        支持模式：
          - "uniform":  均匀随机
          - "gaussian": 高斯分布（默认）
          - "mixture":  高斯 + 均匀混合（mixture_ratio 控制比例）
        """
        mode = sampling_mode.lower()
        if mode == "gaussian":
            return _sample_gaussian(rng, n)
        if mode == "mixture":
            ratio = min(1.0, max(0.0, mixture_ratio))
            n_g = int(round(n * ratio))
            n_u = n - n_g
            xs_g, ys_g = _sample_gaussian(rng, n_g) if n_g > 0 else (np.array([], dtype=np.float32), np.array([], dtype=np.float32))
            xs_u, ys_u = _sample_uniform(rng, n_u) if n_u > 0 else (np.array([], dtype=np.float32), np.array([], dtype=np.float32))
            xs = np.concatenate([xs_g, xs_u]) if n > 0 else np.array([], dtype=np.float32)
            ys = np.concatenate([ys_g, ys_u]) if n > 0 else np.array([], dtype=np.float32)
            if n > 1:
                idx = rng.permutation(n)
                xs = xs[idx]
                ys = ys[idx]
            return xs.astype(np.float32), ys.astype(np.float32)
        return _sample_uniform(rng, n)

    def _sample_zero_density_holes(rng: np.random.Generator) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """随机生成零密度空洞区域（模拟 LiDAR 遮挡）。

        每帧随机生成 1-4 个圆形空洞，半径 3-8 米。
        空洞内的点会被移除，模拟水面遮挡物造成的
        数据缺失。

        返回：
            (cx, cy, rr): 圆心坐标和半径数组
        """
        try:
            cmin, cmax = [int(v) for v in zero_density_hole_count_range]
        except Exception:
            cmin, cmax = 1, 4
        if cmax < cmin:
            cmin, cmax = cmax, cmin
        cmin = max(0, cmin)
        cmax = max(cmin, cmax)
        count = int(rng.integers(cmin, cmax + 1)) if cmax > cmin else cmin
        if count <= 0:
            return (
                np.array([], dtype=np.float32),
                np.array([], dtype=np.float32),
                np.array([], dtype=np.float32),
            )
        try:
            r_min, r_max = [float(v) for v in zero_density_hole_radius_range]
        except Exception:
            r_min, r_max = 3.0, 8.0
        if r_max < r_min:
            r_min, r_max = r_max, r_min
        r_min = max(0.05, r_min)
        r_max = max(r_min, r_max)
        cx = rng.uniform(x_offset, x_offset + length_x, count).astype(np.float32)
        cy = rng.uniform(-width_y / 2.0, width_y / 2.0, count).astype(np.float32)
        rr = rng.uniform(r_min, r_max, count).astype(np.float32)
        return cx, cy, rr

    def _apply_zero_density_holes(
        xs: np.ndarray,
        ys: np.ndarray,
        holes: Tuple[np.ndarray, np.ndarray, np.ndarray],
    ) -> Tuple[np.ndarray, np.ndarray]:
        """移除空洞区域内的采样点。

        对于每个空洞（圆心+半径），移除半径内的所有点。
        若整帧被清空则返回原始点（防止崩溃）。
        """
        if xs.size == 0:
            return xs, ys
        cx, cy, rr = holes
        if cx.size == 0:
            return xs, ys
        keep_mask = np.ones(xs.shape[0], dtype=bool)
        for i in range(cx.size):
            dxh = xs - cx[i]
            dyh = ys - cy[i]
            keep_mask &= (dxh * dxh + dyh * dyh) > (rr[i] * rr[i])
        # 防止整帧被清空
        if not np.any(keep_mask):
            return xs, ys
        return xs[keep_mask], ys[keep_mask]

    def _compute_surface_and_slope(
        xs: np.ndarray,
        ys: np.ndarray,
        t_cur: float,
        comps=None,
    ) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """计算波面高度 z 和斜率 (dz/dx, dz/dy)。

        公式：
          z(x,y,t) = Σ A_j·sin(k_j·(cosθ_j·x + sinθ_j·y) - ω_j·t + φ0_j)
          ∂z/∂x = Σ A_j·k_j·cosθ_j·cos(k_j·(...) - ω_j·t + φ0_j)
          ∂z/∂y = Σ A_j·k_j·sinθ_j·cos(k_j·(...) - ω_j·t + φ0_j)

        注意：必须使用 float64 计算相位，否则 float32 精度下
        k*x (~6.6) 会被 ω*t (~1.5e9) 淹没导致相位丢失。

        返回：
            z:     波面高度 (n,) float32
            dzdx:   x 方向斜率 (n,) float32
            dzdy:   y 方向斜率 (n,) float32
        """
        z_out = np.zeros_like(xs, dtype=np.float32)
        dzdx_out = np.zeros_like(xs, dtype=np.float32)
        dzdy_out = np.zeros_like(xs, dtype=np.float32)
        # 必须用 float64 计算 phase，否则 k*x (~6.6) 被 ω*t (~1.5e9) 在 float32 中淹没
        _xs64 = xs.astype(np.float64)
        _ys64 = ys.astype(np.float64)
        for amp, k, omega, theta, phase0 in (comps_proc if comps is None else comps):
            cth = math.cos(theta)
            sth = math.sin(theta)
            phase = k * (cth * _xs64 + sth * _ys64) - omega * t_cur + phase0
            sin_phase = np.sin(phase).astype(np.float32)
            cos_phase = np.cos(phase).astype(np.float32)
            z_out += float(amp) * sin_phase
            slope_common = (float(amp) * float(k)) * cos_phase
            dzdx_out += slope_common * float(cth)
            dzdy_out += slope_common * float(sth)
        return z_out, dzdx_out, dzdy_out

    def _compute_backface_mask(
        pts_in: np.ndarray,
        dzdx_in: np.ndarray,
        dzdy_in: np.ndarray,
    ) -> np.ndarray:
        """计算背波面掩码（模拟 LiDAR 可见性）。

        原理：
          波面法线 n = (-dz/dx, -dz/dy, 1)
          视线向量 v = p_lidar - p_point
          cos(theta) = (n·v) / (|n|·|v|)

          当 cos(theta) < threshold 时，该点位于背波面
          （LiDAR 不可见或弱可见），这些点以低密度保留。

        返回：
            bool 数组，True = 背波面
        """
        if pts_in.size == 0:
            return np.zeros((0,), dtype=bool)

        normals = np.column_stack(
            (-dzdx_in, -dzdy_in, np.ones_like(dzdx_in, dtype=np.float32))
        ).astype(np.float32)
        view_vec = lidar_origin_np[None, :] - pts_in
        denom = np.linalg.norm(normals, axis=1) * np.linalg.norm(view_vec, axis=1)
        denom = np.maximum(denom, 1e-6)
        cos_inc = np.sum(normals * view_vec, axis=1) / denom
        return (cos_inc < backface_cos_threshold)

    # ── 初始化随机数生成器 ──
    # 三种不同的随机种子，分别用于不同用途：
    #   rng_sample:  空间采样点位置（种子可配，确保可复现性）
    #   rng_backface: 背波面抽样保留（派生种子，与采样独立）
    #   rng_holes:   零密度空洞位置（独立种子，可单独配置）
    #   rng_rot:     旋转角采样（独立种子，可单独配置）
    rng_sample = np.random.default_rng(sample_seed)
    rng_backface = np.random.default_rng(sample_seed + 1009)
    rng_holes = np.random.default_rng(zero_density_hole_seed)
    try:
        lidar_origin_np = np.asarray([float(v) for v in lidar_origin], dtype=np.float32).reshape(3)
    except Exception:
        lidar_origin_np = np.asarray([0.0, 0.0, 2.0], dtype=np.float32)
    if random_sampling:
        # 随机采样点：支持均匀/高斯/混合密度
        xs_flat, ys_flat = _sample_points(rng_sample, n_points)
    else:
        x_vals = np.arange(x_offset, x_offset + length_x + 1e-6, dx, dtype=np.float32)
        y_vals = np.arange(-width_y / 2.0, width_y / 2.0 + 1e-6, dy, dtype=np.float32)
        X, Y = np.meshgrid(x_vals, y_vals, indexing="ij")
        xs_grid = X.ravel().astype(np.float32)
        ys_grid = Y.ravel().astype(np.float32)

    # 第二路独立采样点：用自己的 RNG（种子错开），保证两份点云的位置也不相同
    xs2_flat = ys2_flat = None
    xs2_grid = ys2_grid = None
    rng2_sample = rng2_backface = rng2_holes = None
    if udp2_enable:
        rng2_sample = np.random.default_rng(sample_seed + 7919)
        rng2_backface = np.random.default_rng(sample_seed + 7919 + 1009)
        rng2_holes = np.random.default_rng(zero_density_hole_seed + 7919)
        if random_sampling:
            xs2_flat, ys2_flat = _sample_points(rng2_sample, udp2_n_points)
        else:
            # 规则网格模式：两路共用同一组格点位置（波面高度不同）
            xs2_grid, ys2_grid = xs_grid, ys_grid
    fields = make_fields()

    pub = rospy.Publisher(topic, PointCloud2, queue_size=1)
    pub_rot = rospy.Publisher(rot_topic, Float32MultiArray, queue_size=1)
    pub_params = rospy.Publisher(params_topic, Float64MultiArray, queue_size=1)
    pub_summary = rospy.Publisher(summary_topic, Float32MultiArray, queue_size=1)
    pub_h13 = rospy.Publisher(h13_topic, Float32MultiArray, queue_size=1)

    # Create UDP socket (reused for all frames)
    udp_sock = None
    frame_counter = 0
    if udp_enable:
        udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        rospy.on_shutdown(lambda s=udp_sock: s.close())
        rospy.loginfo("[udp] point cloud output enabled -> %s:%d", udp_target_ip, udp_target_port)

    # 第二路 UDP socket（独立波场 -> C 机）
    udp2_sock = None
    frame_counter2 = 0
    if udp2_enable:
        udp2_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        rospy.on_shutdown(lambda s=udp2_sock: s.close())
        rospy.loginfo("[udp2] 独立波场输出 enabled -> %s:%d", udp2_target_ip, udp2_target_port)

    rate = rospy.Rate(rate_hz)
    t0 = rospy.Time.now().to_sec()
    rng_rot = np.random.default_rng(rot_seed)
    rot_current = np.zeros(3, dtype=np.float32)

    def _sample_rotation() -> np.ndarray:
        """随机采样三轴旋转角 (Roll, Pitch, Yaw)。

        每个轴独立采自 [−max, +max] 均匀分布。
        默认最大角度：Roll=5°, Pitch=5°, Yaw=8°。

        返回：[roll_deg, pitch_deg, yaw_deg] float32
        """
        try:
            rx_max, ry_max, rz_max = [float(v) for v in rot_max_deg]
        except Exception:
            rx_max, ry_max, rz_max = 5.0, 5.0, 8.0
        rx = float(rng_rot.uniform(-rx_max, rx_max))
        ry = float(rng_rot.uniform(-ry_max, ry_max))
        rz = float(rng_rot.uniform(-rz_max, rz_max))
        return np.array([rx, ry, rz], dtype=np.float32)

    def _apply_rotation(pts: np.ndarray, deg: np.ndarray) -> np.ndarray:
        """对点云应用 Z-Y-X 欧拉角旋转。

        旋转顺序：R = Rz(yaw) · Ry(pitch) · Rx(roll)
        即先绕 x 轴转 roll，再绕新 y 轴转 pitch，最后绕新 z 轴转 yaw。

        参数：
            pts: (N, 3) 点云
            deg: [roll_deg, pitch_deg, yaw_deg]

        返回：
            旋转后的点云 (N, 3)
        """
        if pts.size == 0:
            return pts
        rx, ry, rz = np.deg2rad(deg)
        cx, sx = np.cos(rx), np.sin(rx)
        cy, sy = np.cos(ry), np.sin(ry)
        cz, sz = np.cos(rz), np.sin(rz)
        # Rz * Ry * Rx
        R = np.array(
            [
                [cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx],
                [sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx],
                [-sy, cy * sx, cy * cx],
            ],
            dtype=np.float32,
        )
        return (pts @ R.T).astype(np.float32)

    # ── 主循环：以 rate_hz 频率生成并发布点云 ──
    while not rospy.is_shutdown():
        t = rospy.Time.now().to_sec()  # 直接用绝对时间，接收端用 msg.header.stamp.to_sec()
        # ── 连续海况调度：检查是否需要切换 Hs（v20）──
        if _sea_state_active:
            if _sea_state_t0 == 0.0:
                _sea_state_t0 = t
            t_elapsed = t - _sea_state_t0
            hs_now, phase_str = _compute_current_hs(t_elapsed)
            # v29.6: Hs 或浪向任一变化都触发重生成（支持同 Hs 仅变 dir 的工况表）
            _seg_dir = None
            if sea_state_dir_list is not None:
                _cyc = sea_state_duration + transition_duration
                _idx = min(int(t_elapsed // _cyc), len(sea_state_dir_list) - 1)
                _seg_dir = sea_state_dir_list[_idx]
            if (abs(hs_now - _current_hs_target) > 0.01
                    or (_seg_dir is not None
                        and abs(_seg_dir - _current_dir_target) > 0.01)):
                _current_hs_target = hs_now
                if _seg_dir is not None:
                    _current_dir_target = _seg_dir
                _regenerate_comps_for_hs(hs_now, dir_val=_seg_dir)
                rospy.loginfo("[SEA_STATE] t=%.0fs phase=%s Hs=%.3f dir=%s",
                              t_elapsed, phase_str, hs_now,
                              f"{_seg_dir:.1f}" if _seg_dir is not None else "keep")
        if rot_enable and (rot_each_frame or rot_current is None):
            rot_current = _sample_rotation()
        if random_sampling:
            if resample_each_frame:
                xs_flat, ys_flat = _sample_points(rng_sample, n_points)
            xs_cur = xs_flat
            ys_cur = ys_flat
            if bool(rospy.get_param("~zero_density_holes_enable", zero_density_holes_enable)):
                # 每帧随机生成禁采区，且禁采区数量也是随机的
                holes_cur = _sample_zero_density_holes(rng_holes)
                xs_cur, ys_cur = _apply_zero_density_holes(xs_cur, ys_cur, holes_cur)
        else:
            xs_cur = xs_grid
            ys_cur = ys_grid

        # ── 计算波面高度和斜率 ──
        z, dzdx, dzdy = _compute_surface_and_slope(xs_cur, ys_cur, t)
        pts_main = np.column_stack((xs_cur, ys_cur, z)).astype(np.float32)

        # ── 背波面剔除（模拟 LiDAR 视线遮挡） ──
        # 实际场景中，LiDAR 只能看到面向传感器的波面部分。
        # 波面背对传感器的部分信号极弱甚至完全不可见。
        #
        # 处理策略：
        #   1. 前向面（cos(theta) >= threshold）：全部保留
        #      这些点构成波面的主要观测数据
        #   2. 背波面（cos(theta) < threshold）：按比例抽样保留
        #      保留少量背波点用于算法诊断，但不影响主要拟合
        #   3. 保留密度 backface_density=0.15（默认）
        #      意味着背波面只保留约 15% 的点
        #
        # 这样既模拟了真实 LiDAR 的观测特性，
        # 又为拟合和重建提供了足够的数据。
        if backface_enable:
            backface_mask = _compute_backface_mask(pts_main, dzdx, dzdy)
        else:
            backface_mask = np.zeros(pts_main.shape[0], dtype=bool)

        # 前向点全部保留，背波点按密度抽样保留
        front_idx = np.flatnonzero(~backface_mask)
        back_idx = np.flatnonzero(backface_mask)
        keep_density = min(1.0, max(0.0, backface_density))
        if keep_density <= 0.0 or back_idx.size == 0:
            keep_back_idx = np.empty((0,), dtype=np.int64)
        elif keep_density >= 1.0:
            keep_back_idx = back_idx
        else:
            n_keep = int(round(float(back_idx.size) * keep_density))
            if n_keep == 0:
                n_keep = 1
            keep_back_idx = rng_backface.choice(back_idx, size=n_keep, replace=False)
        pts_pub = np.vstack((pts_main[front_idx], pts_main[keep_back_idx])).astype(np.float32)

        # ── 平台旋转扰动 ──
        # 模拟无人船/浮标在波浪中的运动。
        # 如果启用旋转，对整帧点云应用 Z-Y-X 欧拉角旋转。
        # 旋转角（roll, pitch, yaw）每帧随机采样：
        #   - rot_each_frame=True：每帧重新采样
        #   - rot_each_frame=False：固定旋转角（首次采样后不变）
        # 默认最大角度 roll=5°, pitch=5°, yaw=8°。
        if rot_enable:
            pts_pub = _apply_rotation(pts_pub, rot_current)

        # ── 组装 ROS 消息头和发布点云 ──
        header = rospy.Header()
        header.stamp = rospy.Time.now()
        header.frame_id = frame_id
        # ── 发布点云 ──
        cloud = pc2.create_cloud(header, fields, pts_pub)
        pub.publish(cloud)

        # --- UDP point cloud output ---
        if udp_sock is not None:
            _serialize_cloud_to_udp(cloud, udp_target_ip, udp_target_port,
                                    frame_counter, udp_sock)
            frame_counter += 1

        # --- UDP 第二路：独立波场（C 机），与第一路点云完全不同 ---
        if udp2_sock is not None and comps2_proc:
            # 第二路海况调度（仅当配置了 udp2 自己的段级序列）
            if udp2_hs_list:
                if _udp2_t0 == 0.0:
                    _udp2_t0 = t
                _t2_elapsed = t - _udp2_t0
                _hs2_now, _ = _hs_at(udp2_hs_list, udp2_sea_state_duration,
                                     udp2_transition_duration, udp2_hs, _t2_elapsed)
                _dir2_now = udp2_dir_deg
                if udp2_dir_list is not None:
                    _cyc2 = udp2_sea_state_duration + udp2_transition_duration
                    _idx2 = min(int(_t2_elapsed // _cyc2), len(udp2_dir_list) - 1)
                    _dir2_now = udp2_dir_list[_idx2]
                if (abs(_hs2_now - _udp2_cur_hs) > 0.01
                        or abs(_dir2_now - _udp2_cur_dir) > 0.01):
                    _new2 = _make_comps2(_hs2_now, _dir2_now)
                    if _new2[0]:
                        comps2_proc[:] = _new2[0]
                        comps2_pub[:] = _new2[1]
                        _udp2_cur_hs, _udp2_cur_dir = _hs2_now, _dir2_now
                        rospy.loginfo("[UDP2] 波分量已更新: Hs=%.3f dir=%.1f",
                                      _hs2_now, _dir2_now)
            # 采样（第二路自己的点集与空洞）
            if random_sampling:
                _xs2, _ys2 = xs2_flat, ys2_flat
                if zero_density_holes_enable:
                    _xs2, _ys2 = _apply_zero_density_holes(
                        _xs2, _ys2, _sample_zero_density_holes(rng2_holes))
            else:
                _xs2, _ys2 = xs2_grid, ys2_grid
            _z2, _dx2, _dy2 = _compute_surface_and_slope(_xs2, _ys2, t, comps2_proc)
            _pts2_main = np.column_stack((_xs2, _ys2, _z2)).astype(np.float32)
            if backface_enable:
                _bf2 = _compute_backface_mask(_pts2_main, _dx2, _dy2)
            else:
                _bf2 = np.zeros(_pts2_main.shape[0], dtype=bool)
            _f2 = np.flatnonzero(~_bf2)
            _b2 = np.flatnonzero(_bf2)
            _kd2 = min(1.0, max(0.0, backface_density))
            if _kd2 <= 0.0 or _b2.size == 0:
                _kb2 = np.empty((0,), dtype=np.int64)
            elif _kd2 >= 1.0:
                _kb2 = _b2
            else:
                _n2 = max(1, int(round(float(_b2.size) * _kd2)))
                _kb2 = rng2_backface.choice(_b2, size=_n2, replace=False)
            _pts2 = np.vstack((_pts2_main[_f2], _pts2_main[_kb2])).astype(np.float32)
            _header2 = rospy.Header()
            _header2.stamp = header.stamp
            _header2.frame_id = frame_id
            _cloud2 = pc2.create_cloud(_header2, fields, _pts2)
            _serialize_cloud_to_udp(_cloud2, udp2_target_ip, udp2_target_port,
                                    frame_counter2, udp2_sock)
            frame_counter2 += 1
            # 第二路真值参数（分量 amp,wl,period,dir,phase0）
            if comps2_pub:
                _flat2 = []
                for _a, _w, _p, _d, _ph in comps2_pub:
                    _flat2.extend([float(_a), float(_w), float(_p), float(_d), float(_ph)])
                _pay2 = struct.pack('<I', len(_flat2))
                for _v in _flat2:
                    _pay2 += struct.pack('<d', _v)
                udp2_sock.sendto(_pay2, (udp2_target_ip, udp2_params_port))

        # ── 发布生成端波浪参数（每个分量: amp, wl, period, dir_deg, phase0） ──
        # 被 wave_spatiotemporal_fit.py 的 _on_gen_params 接收用作真值参考
        # v20.2: 先准备 flat 数据（ROS 发布和 UDP 转发共用）
        n_comp = len(comps_pub)
        flat = []
        for amp, wl, period, direction_deg, phase0 in comps_pub:
            flat.extend([float(amp), float(wl), float(period), float(direction_deg), float(phase0)])
        # ROS 话题发布（仅有订阅者时）
        if pub_params.get_num_connections() > 0:
            msg_params = Float64MultiArray()
            msg_params.layout.dim = [
                MultiArrayDimension(label="components", size=n_comp, stride=n_comp * 5),
                MultiArrayDimension(label="amp_wl_period_dir_phase0", size=5, stride=5),
            ]
            msg_params.data = flat
            pub_params.publish(msg_params)
        # v20.2: UDP 转发 params_gen 到机器 B 端口 5001（独立于 ROS 订阅者）
        if udp_sock is not None:
            import struct as _struct
            _n_vals = n_comp * 5
            _payload = _struct.pack('<I', _n_vals)
            for v in flat:
                _payload += _struct.pack('<d', v)
            udp_params_port = int(rospy.get_param("~udp_params_port", 5001))
            udp_sock.sendto(_payload, (udp_target_ip, udp_params_port))
        # ── 发布生成端统计量（有义波高 Hs、谱峰周期 Tp、能量加权平均浪向） ──
        if pub_summary.get_num_connections() > 0:
            msg_summary = Float32MultiArray()
            msg_summary.layout.dim = [
                MultiArrayDimension(label="Hs_Tp_DirMean", size=3, stride=3)
            ]
            msg_summary.data = [float(hs_gen), float(tp_gen), float(dir_mean_gen)]
            pub_summary.publish(msg_summary)
        # ── 发布生成端时域有义波高真值（H1/3，零上穿法） ──
        # 与谱矩法 Hs = 4√m₀ 不同，H1/3 是时域统计量
        if pub_h13.get_num_connections() > 0:
            msg_h13 = Float32MultiArray()
            msg_h13.layout.dim = [
                MultiArrayDimension(label="H13_truth_m", size=1, stride=1)
            ]
            msg_h13.data = [float(hs_h13_gen)]
            pub_h13.publish(msg_h13)
        # ── 发布当前帧的旋转角（供接收端诊断/校正用） ──
        # 旋转角以度为单位发布，格式为 [roll_deg, pitch_deg, yaw_deg]。
        # 如果关闭旋转（rot_enable=False），则旋转角固定为 [0,0,0]。
        # 这个话题主要用于标定和误差分析。
        if rot_enable:
            msg = Float32MultiArray()
            msg.layout.dim = [
                MultiArrayDimension(label="roll_pitch_yaw_deg", size=3, stride=3)
            ]
            msg.data = [float(rot_current[0]), float(rot_current[1]), float(rot_current[2])]
            pub_rot.publish(msg)

        # ── 精确节拍控制 ──
        # rospy.Rate 会在每次调用 sleep() 时等待适当的时长，
        # 使得循环频率稳定在 rate_hz（默认 10Hz）。
        # 如果一帧的处理时间超过了周期，sleep() 会立即返回，
        # 下一帧不会延迟追赶，保证数据发布的实时性。
        rate.sleep()


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
