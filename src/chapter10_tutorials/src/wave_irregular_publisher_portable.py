#!/usr/bin/env python3
import math
from functools import lru_cache
from typing import List, Tuple

import socket
import struct

import numpy as np
import rospy
import sensor_msgs.point_cloud2 as pc2
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Float32MultiArray, Float64MultiArray, MultiArrayDimension

from wave_domain_schedule import points_for_length, resolve_domain_segment


class WanderHoleField(object):
    """多游走空洞场（R3.1）：M 个中心独立随机游走，链式剔除圆内点。

    count=1 时初始中心与步进序列与 R2.8/2.9 单点版逐位一致：
    初始 default_rng(seed+1) 先 x 后 y；步进 default_rng(seed) 每实例每帧 1 次
    uniform(0, 2π)（step_m>0）或 normal(0, step_std)；触界反射公式同旧版。
    """

    def __init__(self, count, radius, step_m, step_std, seed, bounds):
        self.count = max(1, int(count))
        self.radius = float(radius)
        self.step_m = float(step_m)
        self.step_std = float(step_std)
        self.bounds = (float(bounds[0]), float(bounds[1]),
                       float(bounds[2]), float(bounds[3]))
        rng0 = np.random.default_rng(int(seed) + 1)
        x_lo, x_hi, y_lo, y_hi = self.bounds
        self._c = np.empty((self.count, 2), dtype=np.float64)
        for k in range(self.count):
            self._c[k, 0] = rng0.uniform(x_lo, x_hi)
            self._c[k, 1] = rng0.uniform(y_lo, y_hi)
        self._rng = np.random.default_rng(int(seed))

    def centers(self):
        return self._c.copy()

    def _reflect(self, k):
        x_lo, x_hi, y_lo, y_hi = self.bounds
        cx = self._c[k, 0]
        cy = self._c[k, 1]
        if cx < x_lo:
            cx = 2.0 * x_lo - cx
        elif cx > x_hi:
            cx = 2.0 * x_hi - cx
        if cy < y_lo:
            cy = 2.0 * y_lo - cy
        elif cy > y_hi:
            cy = 2.0 * y_hi - cy
        self._c[k, 0] = cx
        self._c[k, 1] = cy

    def step(self):
        """每帧推进：各实例独立抽方向/步长，触界反射。"""
        for k in range(self.count):
            if self.step_m > 0.0:
                th = float(self._rng.uniform(0.0, 2.0 * math.pi))
                self._c[k, 0] += self.step_m * math.cos(th)
                self._c[k, 1] += self.step_m * math.sin(th)
            else:
                self._c[k, 0] += float(self._rng.normal(0.0, self.step_std))
                self._c[k, 1] += float(self._rng.normal(0.0, self.step_std))
            self._reflect(k)

    def apply(self, xs, ys):
        """剔除所有圆内点；若整帧被清空则返回原始数组（防崩溃，同旧版）。"""
        if xs.size == 0:
            return xs, ys
        keep = np.ones(xs.shape[0], dtype=bool)
        r2 = self.radius * self.radius
        for k in range(self.count):
            dxh = xs - self._c[k, 0]
            dyh = ys - self._c[k, 1]
            keep &= (dxh * dxh + dyh * dyh) > r2
        if not np.any(keep):
            return xs, ys
        return xs[keep], ys[keep]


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


def _phase_at_time_origin(phase0: float, omega: float, origin_sec: float) -> float:
    """Shift phase so an absolute-clock wave has the requested phase at origin_sec."""
    return math.remainder(float(phase0) + float(omega) * float(origin_sec), 2.0 * math.pi)


def _generate_noise_points(rng, k, mode, x_min, x_max, y_min, y_max,
                           z_min, z_max, sigma_z, surface_fn=None):
    """R4.2：生成每帧噪声点（默认关闭；head-K 约定——返回数组固定置于帧点云头部）。

    mode:
      "uniform" — 空间均匀杂波：x/y 域内均匀撒点，z~U[z_min, z_max]（海杂波/漂浮物）
      "surface" — 贴面软噪声：x/y 同上，z = surface_fn(x,y) + N(0, sigma_z)（泡沫/喷溅，
                  z 向与波面不可分）；surface_fn 为 None 时退回 uniform 的 z 语义
    返回 (k,3) float32；k<=0 返回 (0,3)。
    """
    k = int(k)
    if k <= 0:
        return np.zeros((0, 3), dtype=np.float32)
    xs = rng.uniform(float(x_min), float(x_max), k)
    ys = rng.uniform(float(y_min), float(y_max), k)
    if mode == "surface" and surface_fn is not None:
        zs = np.asarray(surface_fn(xs, ys), dtype=np.float64) + rng.normal(0.0, float(sigma_z), k)
    else:
        zs = rng.uniform(float(z_min), float(z_max), k)
    return np.column_stack((xs, ys, zs)).astype(np.float32)


def _generate_above_surface_noise(rng, k, x_min, x_max, y_min, y_max,
                                  surface_fn, offset_min_m, offset_max_m,
                                  layout="isolated", cluster_count=3,
                                  cluster_spread_xy=(0.5, 0.5)):
    """生成高于真值波面的空中噪点，输出 ``(k,3)`` float32。"""
    k = int(k)
    if k <= 0:
        return np.zeros((0, 3), dtype=np.float32)
    if surface_fn is None:
        raise ValueError("surface_fn is required for above-surface noise")
    if layout not in ("isolated", "clustered"):
        raise ValueError("layout must be 'isolated' or 'clustered'")
    x_min, x_max = float(x_min), float(x_max)
    y_min, y_max = float(y_min), float(y_max)
    if not (x_min < x_max and y_min < y_max):
        raise ValueError("noise domain bounds must be increasing")
    if layout == "isolated":
        xs = rng.uniform(x_min, x_max, k)
        ys = rng.uniform(y_min, y_max, k)
    else:
        n_clusters = max(1, min(int(cluster_count), k))
        centers_x = rng.uniform(x_min, x_max, n_clusters)
        centers_y = rng.uniform(y_min, y_max, n_clusters)
        cluster_ids = rng.integers(0, n_clusters, size=k)
        spread = np.asarray(cluster_spread_xy, dtype=float).reshape(-1)
        if spread.size != 2 or not np.isfinite(spread).all() or np.any(spread < 0.0):
            raise ValueError("cluster_spread_xy must contain two finite nonnegative values")
        xs = np.clip(centers_x[cluster_ids] + rng.normal(0.0, spread[0], k), x_min, x_max)
        ys = np.clip(centers_y[cluster_ids] + rng.normal(0.0, spread[1], k), y_min, y_max)
    eta = np.asarray(surface_fn(xs, ys), dtype=float).reshape(-1)
    if eta.size != k or not np.isfinite(eta).all():
        raise ValueError("surface_fn must return one finite height per input coordinate")
    lo = float(offset_min_m)
    hi = float(offset_max_m)
    if not (np.isfinite(lo) and np.isfinite(hi) and 0.0 < lo <= hi):
        raise ValueError("height offsets must be finite, positive, and ordered")
    zs = eta + rng.uniform(lo, hi, k)
    return np.column_stack((xs, ys, zs)).astype(np.float32)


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


@lru_cache(maxsize=64)
def _jonswap_norm_integral(tp: float, gamma: float = 3.3) -> float:
    """∫ jonswap_spectrum(ω; tp, γ) dω（数值，带缓存）。

    用于把未归一化的 JONSWAP 形状谱缩放到 ∫S dω = Hs²/16。
    """
    o = np.linspace(1e-3, 20.0, 400000)
    op = 2.0 * math.pi / tp
    sig = np.where(o <= op, 0.07, 0.09)
    r = np.exp(-((o - op) ** 2) / (2.0 * sig ** 2 * op ** 2))
    return float(np.trapz((1.0 / o ** 5) * np.exp(-1.25 * (op / o) ** 4) * gamma ** r, o))


def jonswap_bimodal_spectrum(
    omega: float,
    hs: float,
    tp1: float,
    tp2: float,
    frac2: float,
    gamma: float = 3.3,
) -> float:
    """双峰（双 JONSWAP 叠加）谱，能量守恒。

    S(ω) = S_J(ω; Hs1, Tp1) + S_J(ω; Hs2, Tp2)，其中
        Hs1 = Hs·√(1-frac2)，Hs2 = Hs·√frac2
    两峰各自归一化到 ∫S_J dω = Hs_i²/16，故总 ∫S dω = Hs²/16（能量守恒），
    frac2 即第二峰（涌浪）的能量占比。

    物理含义：风浪（高频、Tp1）+ 涌浪（低频、Tp2 > Tp1）混合海况。

    参数：
        omega: 圆频率 (rad/s)
        hs:    总有效波高 (m)
        tp1:   第一峰（风浪）谱峰周期 (s)
        tp2:   第二峰（涌浪）谱峰周期 (s)
        frac2: 第二峰能量占比 (0~1)
        gamma: 峰增强因子

    返回：
        谱密度值（已按 Hs 归一化）
    """
    if omega <= 0.0:
        return 0.0
    hs1 = hs * math.sqrt(max(0.0, 1.0 - frac2))
    hs2 = hs * math.sqrt(max(0.0, frac2))
    i1 = _jonswap_norm_integral(tp1, gamma)
    i2 = _jonswap_norm_integral(tp2, gamma)
    s = 0.0
    if i1 > 0.0 and hs1 > 0.0:
        s += (hs1 ** 2 / 16.0 / i1) * jonswap_spectrum(omega, hs1, tp1, gamma)
    if i2 > 0.0 and hs2 > 0.0:
        s += (hs2 ** 2 / 16.0 / i2) * jonswap_spectrum(omega, hs2, tp2, gamma)
    return s


def ochi_hubble_component(omega: float, hs_i: float, tp_i: float, lam: float) -> float:
    """Ochi-Hubble 单分量谱（已归一化：∫S dω = hs_i²/16）。

    Ochi & Hubble (1973) 六参数谱的单个谱峰分量：

        S(ω) = (hs_i²/4) · ((4λ+1)/4)^λ / Γ(λ)
               · ω_p^(4λ) · ω^-(4λ+1) · exp[ -((4λ+1)/4)·(ω_p/ω)^4 ]

    其中 ω_p = 2π/T_p，λ 为形状参数（谱宽，λ 越小越宽），Γ 为 Gamma 函数。

    归一化与谱峰位置均已数值核验：
      - ∫S dω / (hs_i²/16) = 1.000000（λ∈[0.5,5]、Hs∈[0.5,4] 全组合）
      - 谱峰精确落在 ω = ω_p（解析：峰条件化成 ω⁴ = ω_p⁴）

    注意：文献中该式常被转写为 ω_p^(-4λ) 形式，但那样**不能归一化**
    （∫S/(Hs²/16) 随 λ 从 0.80 变到 0.24）；此处用自推导的规范形式。

    参数：
        omega: 圆频率 (rad/s)
        hs_i:  该分量的有义波高 (m)
        tp_i:  该分量的谱峰周期 (s)
        lam:   形状参数 λ（>0；λ 小=谱宽，λ 大=谱窄）

    返回：
        谱密度 (m²·s/rad)
    """
    if omega <= 0.0 or hs_i <= 0.0 or tp_i <= 0.0 or lam <= 0.0:
        return 0.0
    wp = 2.0 * math.pi / tp_i
    c = 4.0 * lam + 1.0
    coef = (c / 4.0) ** lam / math.gamma(lam)
    # ω^-(4λ+1) 在 ω→0 时发散，但 exp(-c/4·(wp/ω)^4) 以指数速度抑制之；
    # 加下界保护避免下溢/溢出。
    if omega < 1e-8:
        return 0.0
    ratio = (wp / omega) ** 4
    if ratio > 700.0:          # exp(-175) 已远低于任何有意义量级
        return 0.0
    return (hs_i ** 2 / 4.0) * coef * (wp ** (4.0 * lam)) * (omega ** (-c)) * math.exp(-c / 4.0 * ratio)


def ochi_hubble_bimodal_spectrum(
    omega: float,
    hs: float,
    tp1: float,
    tp2: float,
    frac2: float,
    lam1: float = 0.8,
    lam2: float = 3.0,
) -> float:
    """Ochi-Hubble 双峰谱（风浪峰 + 涌浪峰），能量守恒。

        S(ω) = S_OH(ω; Hs₁, Tp₁, λ₁) + S_OH(ω; Hs₂, Tp₂, λ₂)

    两分量各按 Hs_i 归一化到 Hs_i²/16：
        Hs₁ = Hs·√(1-frac2)，Hs₂ = Hs·√frac2
    故总能量 ∫S dω = Hs₁²/16 + Hs₂²/16 = Hs²/16（精确守恒），
    frac2 即第二峰（涌浪）的能量占比。

    典型海况参数：λ₁≈0.8（风浪谱宽）、λ₂≈3.0（涌浪谱窄）。

    参数：
        omega: 圆频率 (rad/s)
        hs:    总有效波高 (m)
        tp1:   第一峰（风浪）谱峰周期 (s)
        tp2:   第二峰（涌浪）谱峰周期 (s)
        frac2: 第二峰能量占比 (0~1)
        lam1:  第一峰形状参数 λ₁
        lam2:  第二峰形状参数 λ₂

    返回：
        谱密度 (m²·s/rad)
    """
    if omega <= 0.0:
        return 0.0
    f2 = min(1.0, max(0.0, float(frac2)))
    hs1 = hs * math.sqrt(max(0.0, 1.0 - f2))
    hs2 = hs * math.sqrt(f2)
    s = 0.0
    if hs1 > 0.0:
        s += ochi_hubble_component(omega, hs1, tp1, lam1)
    if hs2 > 0.0:
        s += ochi_hubble_component(omega, hs2, tp2, lam2)
    return s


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
    tp2: float = 0.0,
    frac2: float = 0.0,
) -> List[Tuple[float, float, float, float, float]]:
    """将 JONSWAP 谱离散为 n_comp 个正弦分量。

    单峰（默认）：
      两种离散模式：
      - equal_energy=False：均匀 Δomega 间隔
        振幅 A_i = sqrt(2·S(omega_i)·Δomega)
        缩放后满足 ΣA_i²/2 = Hs²/16
      - equal_energy=True：等能量（CDF逆变换）离散
        每个分量携带相同波能量，振幅相等

    双峰（tp2>0 且 frac2>0）：叠加第二峰构成双 JONSWAP 谱
      S(ω) = S_J(ω;Hs√(1-frac2),Tp) + S_J(ω;Hs√frac2,tp2)
      两峰各归一化到 Hs_i²/16（能量守恒，总能量仍为 Hs²/16）；
      等能量分箱会自动按能量把 N 个分量分配到两峰。
      频率范围自动扩展到覆盖 ωp2（第二峰）。

    参数：
        hs:             有义波高 (m)
        tp:             谱峰周期 (s)（第一峰/风浪峰）
        dir_deg:        波向 (度)
        n_comp:         分量数
        omega_min_f:    最小频率因子 (×ωp)
        omega_max_f:    最大频率因子 (×ωp)
        gamma:          峰增强因子（默认 3.3）
        seed:           随机种子
        equal_energy:   是否使用等能量离散
        dir_spread_deg: 方向谱展宽（度，0=长峰）
        dir_n_sub:      每频率方向子波数（短峰波）
        tp2:            第二峰（涌浪）谱峰周期 (s)，0=单峰
        frac2:          第二峰能量占比 (0~1)

    返回：
        [(amp, wl, period, dir_deg, phase0), ...]
    """
    G = 9.81
    omega_p = 2.0 * math.pi / tp
    # 双峰：频率下限须覆盖频率更低的第二峰
    _bimodal = tp2 > 0.0 and 0.0 < frac2 < 1.0
    if _bimodal:
        omega_lo_p = min(omega_p, 2.0 * math.pi / tp2)
        spec_fn = lambda o: jonswap_bimodal_spectrum(o, hs, tp, tp2, frac2, gamma)
    else:
        omega_lo_p = omega_p
        spec_fn = lambda o: jonswap_spectrum(o, hs, tp, gamma)
    omega_min = omega_min_f * omega_lo_p
    omega_max = omega_max_f * omega_p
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
    S_vals = [spec_fn(o) for o in omegas]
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


def generate_ochi_components(
    hs: float,
    tp: float,
    dir_deg: float,
    n_comp: int,
    omega_min_f: float = 0.5,
    omega_max_f: float = 3.0,
    seed: int = 42,
    equal_energy: bool = True,
    dir_spread_deg: float = 0.0,
    dir_n_sub: int = 3,
    tp2: float = 0.0,
    frac2: float = 0.0,
    lam1: float = 0.8,
    lam2: float = 3.0,
) -> List[Tuple[float, float, float, float, float]]:
    """将 Ochi-Hubble 双峰谱离散为 n_comp 个正弦分量。

    谱型（两峰各按 Hs_i 归一化，总能量守恒 ∫S dω = Hs²/16）：

        S(ω) = S_OH(ω; Hs√(1-w), Tp₁, λ₁) + S_OH(ω; Hs√w, Tp₂, λ₂)

    与 generate_jonswap_components 的模式一致（两种离散方式、可选短峰波方向分箱、
    频率下限自动覆盖更低频的第二峰），便于跨谱型对比。

    参数：
        hs:       总有义波高 (m)
        tp:       第一峰（风浪）谱峰周期 (s)
        dir_deg:  波向 (度)
        n_comp:   分量数
        equal_energy: True=等能量（CDF逆变换，等振幅）；False=均匀 Δω
        tp2:      第二峰（涌浪）谱峰周期 (s)；<=0 时退化为单峰
        frac2:    第二峰能量占比 (0~1)
        lam1/lam2: 两峰形状参数 λ（λ 小=谱宽）
        dir_spread_deg/dir_n_sub: 短峰波方向展宽

    返回：
        [(amp, wl, period, dir_deg, phase0), ...]
    """
    G = 9.81
    omega_p = 2.0 * math.pi / tp
    _bimodal = tp2 > 0.0 and 0.0 < frac2 < 1.0
    if _bimodal:
        # 频率下限须覆盖频率更低的第二峰
        omega_lo_p = min(omega_p, 2.0 * math.pi / tp2)
        spec_fn = lambda o: ochi_hubble_bimodal_spectrum(o, hs, tp, tp2, frac2, lam1, lam2)
    else:
        omega_lo_p = omega_p
        spec_fn = lambda o: ochi_hubble_component(o, hs, tp, lam1)
    omega_min = omega_min_f * omega_lo_p
    omega_max = omega_max_f * omega_p
    rng = np.random.default_rng(seed)

    # 短峰波方向分箱（与 JONSWAP/ISSC 版一致）；spread=0 退化为长峰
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
        # 等能量（CDF逆变换）离散：每分量携带相同能量，振幅相等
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

    # 均匀 Δω 间隔
    d_omega = (omega_max - omega_min) / n_comp
    omegas = [omega_min + (i + 0.5) * d_omega for i in range(n_comp)]
    S_vals = [spec_fn(o) for o in omegas]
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
    # ── R5.11 区域调度：按仿真时间切换点云区域（空=不切，保持既有行为）──
    _domain_sched_raw = str(rospy.get_param("~domain_schedule", "") or "").strip()
    _domain_lengths = [float(v) for v in _domain_sched_raw.split(",") if v.strip()]
    _domain_duration = float(rospy.get_param("~domain_duration", 0.0))
    _domain_density = float(rospy.get_param("~domain_density", 1.0))
    _domain_seg = -1
    if _domain_lengths:
        rospy.loginfo("[DOMAIN] schedule=%s duration=%.0fs density=%.2f/m2",
                      _domain_sched_raw, _domain_duration, _domain_density)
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
    # 随机洞位置刷新率（Hz）：0=每帧重采；>0=位置按 1/hz 秒节流保持（R2.9）
    zero_density_hole_refresh_hz = float(rospy.get_param("~zero_density_hole_refresh_hz", 0.0))
    # ── 游走空洞参数（R2.8）：中心随机游走的空洞，默认关闭 ──
    wander_hole_enable = bool(rospy.get_param("~wander_hole_enable", False))
    wander_hole_radius = float(rospy.get_param("~wander_hole_radius", 1.5))
    wander_hole_step_std = float(rospy.get_param("~wander_hole_step_std", 0.02))
    wander_hole_seed = int(rospy.get_param("~wander_hole_seed", 2027))
    wander_hole_count = int(rospy.get_param("~wander_hole_count", 1))  # R3.1: 游走子数量
    # 固定步长模式（R2.9）：>0 时每帧走固定 step_m 米、方向均匀随机，
    # 期望速率 = step_m × rate；0 时沿用 step_std 高斯步进
    wander_hole_step_m = float(rospy.get_param("~wander_hole_step_m", 0.0))
    # R2.10: 空白约束窗——随机/游走空洞中心限制在 [holes_x_min, holes_x_max]。
    # 默认 None 时退化为整个生成域（与 R2.8/R2.9 行为一致）。
    _holes_x_min_param = rospy.get_param("~holes_x_min", None)
    _holes_x_max_param = rospy.get_param("~holes_x_max", None)
    holes_x_min = float(_holes_x_min_param) if _holes_x_min_param is not None else x_offset
    holes_x_max = float(_holes_x_max_param) if _holes_x_max_param is not None else (x_offset + length_x)
    rot_enable = bool(rospy.get_param("~rot_enable", True))
    rot_topic = rospy.get_param("~rot_topic", "/wave/rot_angles")
    rot_max_deg = rospy.get_param("~rot_max_deg", [5.0, 5.0, 8.0])
    rot_seed = int(rospy.get_param("~rot_seed", 7))
    rot_each_frame = bool(rospy.get_param("~rot_each_frame", False))
    # 姿态施加方向约定（与 wave_irregular_publisher.py 一致）：
    #   sensor：物理正确 —— 船体姿态 R_w 时传感器观测为 p_lidar = R_wᵀ·p_level，
    #           行向量形式 pts @ R_w，与同时发布的 IMU/角度自洽。
    #   legacy：历史行为 pts @ R_wᵀ，与发布姿态反向；重建端补偿会双重施加。
    rot_apply_sense = str(rospy.get_param("~rot_apply_sense", "sensor")).strip().lower()
    if rot_apply_sense not in ("sensor", "legacy"):
        rospy.logwarn("[rot] rot_apply_sense=%s 非法，回退为 sensor", rot_apply_sense)
        rot_apply_sense = "sensor"
    # 姿态信号形态：legacy=逐帧随机跳变；sine=连续正弦（可复现的平台运动）；
    # random_walk=有界随机游走。运动矩阵用 sine，避免“跳变噪声”混淆补偿评估。
    rot_signal_mode = str(rospy.get_param("~rot_signal_mode", "legacy")).strip().lower()
    rot_sine_amp_deg = rospy.get_param("~rot_sine_amp_deg", [2.0, 2.0, 0.0])
    rot_sine_freq_hz = rospy.get_param("~rot_sine_freq_hz", [0.05, 0.07, 0.0])
    rot_walk_step_deg = rospy.get_param("~rot_walk_step_deg", [0.15, 0.15, 0.0])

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
    # ── R4.2 噪声注入参数（默认全关，向后兼容）──
    # head-K 约定：噪声点固定放帧点云数组头部前 K 个，供离线 bag 精标按位置取真值
    noise_enable = bool(rospy.get_param("~noise_enable", False))
    noise_mode = str(rospy.get_param("~noise_mode", "uniform"))
    noise_per_frame = int(rospy.get_param("~noise_per_frame", 0))
    noise_z_min = float(rospy.get_param("~noise_z_min", -1.5))
    noise_z_max = float(rospy.get_param("~noise_z_max", 1.5))
    noise_sigma_z = float(rospy.get_param("~noise_sigma_z", 0.2))
    noise_seed = int(rospy.get_param("~noise_seed", 2028))
    noise_layout = str(rospy.get_param("~noise_layout", "isolated"))
    noise_offset_min_hs = float(rospy.get_param("~noise_offset_min_hs", 0.25))
    noise_offset_max_hs = float(rospy.get_param("~noise_offset_max_hs", 1.0))
    noise_cluster_count = int(rospy.get_param("~noise_cluster_count", 3))
    noise_cluster_spread_xy = rospy.get_param("~noise_cluster_spread_xy", [0.5, 0.5])
    rospy.set_param("~noise_live", int(noise_per_frame) if noise_enable else 0)
    if noise_enable:
        rospy.loginfo("[NOISE] enable mode=%s K=%d z=[%.2f,%.2f] sigma=%.2f seed=%d",
                      noise_mode, noise_per_frame, noise_z_min, noise_z_max, noise_sigma_z, noise_seed)
    # LiDAR 安装位置（x, y, z），用于计算视线向量
    lidar_origin = rospy.get_param("~lidar_origin", [0.0, 0.0, 2.0])
    # ── 波致姿态（用于可视化横摇/纵摇/垂荡）──
    # 启用后不再随机采样旋转角，而按船位处波面解析解给出物理响应：
    #   heave = η(x0,y0,t)·gain
    #   pitch = −atan(∂η/∂x·gain)，roll = atan(∂η/∂y·gain)
    # 发布 /wave/rot_angles [roll,pitch,yaw] 与 /wave/heave [heave_m]
    rot_from_wave_enable = bool(rospy.get_param("~rot_from_wave_enable", False))
    rot_response_gain = float(rospy.get_param("~rot_response_gain", 1.0))
    heave_topic = str(rospy.get_param("~heave_topic", "/wave/heave"))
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

    # --- UDP point cloud output ---
    udp_enable = bool(rospy.get_param("~udp_enable", False))
    udp_target_ip = str(rospy.get_param("~udp_target_ip", "192.168.1.100"))
    udp_target_port = int(rospy.get_param("~udp_target_port", 5000))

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
    # 双峰 JONSWAP（风浪 + 涌浪）：bimodal_tp_ratio = Tp2/Tp1，bimodal_frac = 涌浪能量占比
    jonswap_bimodal_enable = bool(rospy.get_param("~jonswap_bimodal_enable", False))
    jonswap_bimodal_tp_ratio = float(rospy.get_param("~jonswap_bimodal_tp_ratio", 1.35))
    jonswap_bimodal_frac = float(rospy.get_param("~jonswap_bimodal_frac", 0.35))

    # Ochi-Hubble 双峰谱参数（ochi_enable=True 时优先级最高）
    # S(ω) = S_OH(ω; Hs√(1-w2), Tp1, λ1) + S_OH(ω; Hs√w2, Tp2, λ2)
    # 注意：λ 大=谱窄=峰高。λ2>λ1 时若 Tp2/Tp1 太小，两峰会融合成单峰，
    # 故下方 ochi_tp_ratio 默认 2.0（已数值扫过：谷深 0.75，真双峰）。
    ochi_enable = bool(rospy.get_param("~ochi_enable", False))
    ochi_hs = float(rospy.get_param("~ochi_hs", issc_hs))
    ochi_tp = tp_from_auto(tp_auto, ochi_hs, float(rospy.get_param("~ochi_tp", issc_tp)))
    if tp_auto and ochi_enable:
        rospy.loginfo("[TP_AUTO] OCHI Tp1=5.1·sqrt(%.2f)=%.2fs", ochi_hs, ochi_tp)
    ochi_dir_deg = float(rospy.get_param("~ochi_dir_deg", issc_dir_deg))
    ochi_n_components = int(rospy.get_param("~ochi_n_components", issc_n_components))
    ochi_omega_min_f = float(rospy.get_param("~ochi_omega_min_factor", 0.5))
    ochi_omega_max_f = float(rospy.get_param("~ochi_omega_max_factor", 3.0))
    ochi_phase_seed = int(rospy.get_param("~ochi_phase_seed", 42))
    ochi_equal_energy = bool(rospy.get_param("~ochi_equal_energy", True))
    ochi_lambda1 = float(rospy.get_param("~ochi_lambda1", 1.5))
    ochi_lambda2 = float(rospy.get_param("~ochi_lambda2", 3.0))
    ochi_tp_ratio = float(rospy.get_param("~ochi_tp_ratio", 2.0))
    ochi_frac2 = float(rospy.get_param("~ochi_frac2", 0.35))
    ochi_bimodal_enable = bool(rospy.get_param("~ochi_bimodal_enable", True))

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

    # ── 波浪分量生成优先级：OCHI > JONSWAP > ISSC > 手动定义 ──
    if ochi_enable:
        _oh_tp2 = ochi_tp * ochi_tp_ratio if ochi_bimodal_enable else 0.0
        _oh_f2 = ochi_frac2 if ochi_bimodal_enable else 0.0
        components = generate_ochi_components(
            ochi_hs, ochi_tp, ochi_dir_deg,
            ochi_n_components, ochi_omega_min_f, ochi_omega_max_f,
            ochi_phase_seed,
            equal_energy=ochi_equal_energy,
            dir_spread_deg=dir_spread_deg, dir_n_sub=dir_n_sub,
            tp2=_oh_tp2, frac2=_oh_f2,
            lam1=ochi_lambda1, lam2=ochi_lambda2,
        )
        rospy.loginfo(
            "[OCHI] Hs=%.3f m  Tp1=%.2f s  dir=%.1f deg  N=%d  seed=%d  %s%s",
            ochi_hs, ochi_tp, ochi_dir_deg, ochi_n_components, ochi_phase_seed,
            "(equal-energy sampling)" if ochi_equal_energy else "(uniform Δω)",
            (f"  [BIMODAL] lam=(%.2f,%.2f) Tp2=%.2f frac2=%.2f"
             % (ochi_lambda1, ochi_lambda2, _oh_tp2, _oh_f2)) if _oh_tp2 > 0 else "",
        )
        if not components:
            rospy.logerr("[OCHI] Component generation failed; nothing to publish")
            return
    elif jonswap_enable:
        _jw_tp2 = jonswap_tp * jonswap_bimodal_tp_ratio if jonswap_bimodal_enable else 0.0
        _jw_f2 = jonswap_bimodal_frac if jonswap_bimodal_enable else 0.0
        components = generate_jonswap_components(
            jonswap_hs, jonswap_tp, jonswap_dir_deg,
            jonswap_n_components, jonswap_omega_min_f, jonswap_omega_max_f,
            jonswap_gamma, jonswap_phase_seed,
            equal_energy=jonswap_equal_energy,
            dir_spread_deg=dir_spread_deg, dir_n_sub=dir_n_sub,
            tp2=_jw_tp2, frac2=_jw_f2,
        )
        rospy.loginfo(
            "[JONSWAP] Hs=%.3f m  Tp=%.2f s  dir=%.1f deg  N=%d  gamma=%.1f  seed=%d  %s%s",
            jonswap_hs, jonswap_tp, jonswap_dir_deg, jonswap_n_components,
            jonswap_gamma, jonswap_phase_seed,
            "(equal-energy sampling)" if jonswap_equal_energy else "(uniform Δω)",
            f"  [BIMODAL] Tp2={_jw_tp2:.2f}s frac2={_jw_f2:.2f}" if _jw_tp2 > 0 else "",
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
    phase_lock_to_start = bool(rospy.get_param("~phase_lock_to_start", False))
    phase_origin_sec = 0.0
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
        nonlocal comps_proc, comps_pub, hs_gen, tp_gen, dir_mean_gen, hs_h13_gen, issc_dir_deg, jonswap_dir_deg, ochi_dir_deg
        if dir_val is not None:
            issc_dir_deg = dir_val
            jonswap_dir_deg = dir_val
            ochi_dir_deg = dir_val
        tp_val = tp_from_auto(tp_auto, hs_val, float(rospy.get_param("~issc_tp", 5.5)))
        # Ochi-Hubble 模式：换段必须用同谱形重生成（否则会静默切谱）
        if ochi_enable:
            _oh_tp2 = tp_val * ochi_tp_ratio if ochi_bimodal_enable else 0.0
            _oh_f2 = ochi_frac2 if ochi_bimodal_enable else 0.0
            new_components = generate_ochi_components(
                hs_val, tp_val, ochi_dir_deg,
                ochi_n_components, ochi_omega_min_f, ochi_omega_max_f,
                ochi_phase_seed,
                equal_energy=ochi_equal_energy,
                dir_spread_deg=dir_spread_deg, dir_n_sub=dir_n_sub,
                tp2=_oh_tp2, frac2=_oh_f2,
                lam1=ochi_lambda1, lam2=ochi_lambda2,
            )
        # v27.5: JONSWAP 模式下换段 regenerate 同谱形（原硬编码 ISSC 会静默切谱）
        elif jonswap_enable:
            _jw_tp2 = tp_val * jonswap_bimodal_tp_ratio if jonswap_bimodal_enable else 0.0
            _jw_f2 = jonswap_bimodal_frac if jonswap_bimodal_enable else 0.0
            new_components = generate_jonswap_components(
                hs_val, tp_val, jonswap_dir_deg,
                issc_n_components, issc_omega_min_factor, issc_omega_max_factor,
                jonswap_gamma, issc_phase_seed,
                equal_energy=jonswap_equal_energy,
                dir_spread_deg=dir_spread_deg, dir_n_sub=dir_n_sub,
                tp2=_jw_tp2, frac2=_jw_f2,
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
            if phase_lock_to_start:
                phase0 = _phase_at_time_origin(phase0, omega, phase_origin_sec)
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
            _cr = zero_density_hole_count_range
            if isinstance(_cr, str):
                # roslaunch 可能把列表参数传成字符串（无 type="yaml" 时）
                import ast
                _cr = ast.literal_eval(_cr)
            cmin, cmax = [int(v) for v in _cr]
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
            _rr = zero_density_hole_radius_range
            if isinstance(_rr, str):
                import ast
                _rr = ast.literal_eval(_rr)
            r_min, r_max = [float(v) for v in _rr]
        except Exception:
            r_min, r_max = 3.0, 8.0
        if r_max < r_min:
            r_min, r_max = r_max, r_min
        r_min = max(0.05, r_min)
        r_max = max(r_min, r_max)
        cx = rng.uniform(holes_x_min, holes_x_max, count).astype(np.float32)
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
        for amp, k, omega, theta, phase0 in comps_proc:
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
    rng_wander = np.random.default_rng(wander_hole_seed)
    # R3.1: 多游走空洞场（含 count=1 兼容模式，构造即初始化，跨帧保持）
    _wander_bounds = (holes_x_min + wander_hole_radius + 0.1,
                      holes_x_max - wander_hole_radius - 0.1,
                      -width_y / 2.0 + wander_hole_radius + 0.1,
                      width_y / 2.0 - wander_hole_radius - 0.1)
    wander_field = WanderHoleField(wander_hole_count, wander_hole_radius,
                                   wander_hole_step_m, wander_hole_step_std,
                                   wander_hole_seed, _wander_bounds)
    _wc_t = -1e18  # 游走中心遥测节流
    holes_cur = None  # 随机洞位置缓存（refresh_hz 节流用）
    holes_t = -1e18  # 上次随机洞刷新时刻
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
    fields = make_fields()

    pub = rospy.Publisher(topic, PointCloud2, queue_size=1)
    pub_rot = rospy.Publisher(rot_topic, Float32MultiArray, queue_size=1)
    # /wave/heave: [heave_m]，船位处垂荡（随波面升沉），仅 rot_from_wave_enable=true 时发布
    pub_heave = rospy.Publisher(heave_topic, Float32MultiArray, queue_size=1)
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

    rate = rospy.Rate(rate_hz)
    t0 = rospy.Time.now().to_sec()
    rng_rot = np.random.default_rng(rot_seed)
    rng_noise = np.random.default_rng(noise_seed)
    rot_current = np.zeros(3, dtype=np.float32)
    heave_cur = 0.0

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

    # 连续姿态状态：sine 模式用固定初相，random_walk 模式用累积游走
    try:
        _sine_amp = np.array([float(v) for v in rot_sine_amp_deg], dtype=np.float32)
        _sine_freq = np.array([float(v) for v in rot_sine_freq_hz], dtype=np.float32)
        _walk_step = np.array([float(v) for v in rot_walk_step_deg], dtype=np.float32)
    except Exception:
        _sine_amp = np.array([2.0, 2.0, 0.0], dtype=np.float32)
        _sine_freq = np.array([0.05, 0.07, 0.0], dtype=np.float32)
        _walk_step = np.array([0.15, 0.15, 0.0], dtype=np.float32)
    _sine_phase = rng_rot.uniform(0.0, 2.0 * math.pi, 3).astype(np.float32)

    def _continuous_rotation(t_rel: float) -> np.ndarray:
        """按 rot_signal_mode 给出连续姿态角（度）。"""
        if rot_signal_mode == "sine":
            val = _sine_amp * np.sin(2.0 * math.pi * _sine_freq * float(t_rel)
                                     + _sine_phase)
            return val.astype(np.float32)
        if rot_signal_mode == "random_walk":
            noise = rng_rot.normal(0.0, 1.0, 3).astype(np.float32) * _walk_step
            rot_current[:] = rot_current + noise
            try:
                lim = np.array([float(v) for v in rot_max_deg], dtype=np.float32)
            except Exception:
                lim = np.array([5.0, 5.0, 8.0], dtype=np.float32)
            rot_current[:] = np.clip(rot_current, -lim, lim)
            return rot_current.astype(np.float32)
        return _sample_rotation()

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
        if rot_apply_sense == "legacy":
            # 历史行为：pts @ R_wᵀ，与下面发布的角度方向相反
            return (pts @ R.T).astype(np.float32)
        # sensor：船体姿态 R_w 时传感器观测为 p_lidar = R_wᵀ·p_level，
        # 行向量形式即 p_lidar_row = p_level_row @ R_w，与发布的角度自洽。
        return (pts @ R).astype(np.float32)

    # ── 主循环：以 rate_hz 频率生成并发布点云 ──
    if phase_lock_to_start:
        phase_origin_sec = rospy.Time.now().to_sec()
        for i, (amp, k, omega, theta, phase0) in enumerate(comps_proc):
            phase0 = _phase_at_time_origin(phase0, omega, phase_origin_sec)
            comps_proc[i] = (amp, k, omega, theta, phase0)
            old = comps_pub[i]
            comps_pub[i] = (old[0], old[1], old[2], old[3], phase0)
        hs_h13_gen = compute_time_domain_h13(comps_pub, h13_window_sec, h13_dt)
        if not np.isfinite(hs_h13_gen):
            hs_h13_gen = hs_gen
        rospy.loginfo("[PHASE_LOCK] relative phase origin fixed at generator start")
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
        # ── R5.11 区域调度：按仿真时间切换点云区域 ──
        if _domain_lengths:
            _len_now, _seg_idx = resolve_domain_segment(
                t - t0, _domain_lengths, _domain_duration)
            if _seg_idx != _domain_seg:
                _domain_seg = _seg_idx
                length_x = _len_now
                x_offset = -0.5 * _len_now
                width_y = _len_now
                n_points = points_for_length(_len_now, _domain_density)
                rospy.loginfo(
                    "[DOMAIN] t_sim=%.0fs seg=%d L=%.1fm n_points=%d x=[%.2f,%.2f] y=[%.2f,%.2f]",
                    t - t0, _seg_idx, _len_now, n_points, x_offset,
                    x_offset + length_x, -width_y / 2.0, width_y / 2.0)
        if rot_from_wave_enable:
            # 船位处波面响应：垂荡=η，姿态由波面斜率给出（浮体随浪面）
            _sh = np.array([float(lidar_origin[0])], dtype=np.float32)
            _sw = np.array([float(lidar_origin[1])], dtype=np.float32)
            _z0, _sx0, _sy0 = _compute_surface_and_slope(_sh, _sw, t)
            heave_cur = float(_z0[0]) * rot_response_gain
            _pitch = -math.degrees(math.atan(float(_sx0[0]) * rot_response_gain))
            _roll = math.degrees(math.atan(float(_sy0[0]) * rot_response_gain))
            rot_current = np.array([_roll, _pitch, 0.0], dtype=np.float32)
        elif rot_enable and (rot_each_frame or rot_current is None
                             or rot_signal_mode in ("sine", "random_walk")):
            # 连续模式每帧都更新；legacy 模式按 rot_each_frame 决定是否重采
            rot_current = _continuous_rotation(t - t0)
        if random_sampling:
            if resample_each_frame:
                xs_flat, ys_flat = _sample_points(rng_sample, n_points)
            xs_cur = xs_flat
            ys_cur = ys_flat
            if bool(rospy.get_param("~zero_density_holes_enable", zero_density_holes_enable)):
                # 随机禁采区：refresh_hz>0 时位置按 1/hz 秒节流保持，否则每帧重采
                if (holes_cur is None or zero_density_hole_refresh_hz <= 0.0
                        or t - holes_t >= 1.0 / zero_density_hole_refresh_hz):
                    holes_cur = _sample_zero_density_holes(rng_holes)
                    holes_t = t
                    # R3.1 遥测：当前随机洞 (cx,cy,rr)*N，供 manifest/复查
                    rospy.set_param("~random_holes_live", np.concatenate(
                        [holes_cur[0], holes_cur[1], holes_cur[2]]).astype(float).tolist())
                xs_cur, ys_cur = _apply_zero_density_holes(xs_cur, ys_cur, holes_cur)
            if bool(rospy.get_param("~wander_hole_enable", wander_hole_enable)):
                # 游走空洞（R3.1 多实例）：每帧各自步进 + 链式剔除
                wander_field.step()
                xs_cur, ys_cur = wander_field.apply(xs_cur, ys_cur)
                if t - _wc_t >= 1.0:
                    _wc_t = t
                    # R3.1 遥测：游走中心 (cx,cy)*M，供 manifest/复查
                    rospy.set_param("~wander_centers_live",
                                    wander_field.centers().ravel().tolist())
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

        # ── R4.2 噪声注入（默认关闭；head-K 约定：噪声点固定帧数组前 K 个）──
        # 注入位于背波面剔除之后、平台旋转之前（传感器系杂波，随旋转一并进入接收端）
        if noise_enable and noise_per_frame > 0:
            if noise_mode == "above_surface":
                noise_pts = _generate_above_surface_noise(
                    rng_noise, int(noise_per_frame),
                    float(x_offset), float(x_offset + length_x),
                    -float(width_y) / 2.0, float(width_y) / 2.0,
                    lambda nx, ny: _compute_surface_and_slope(nx, ny, t)[0],
                    noise_offset_min_hs * hs_now,
                    noise_offset_max_hs * hs_now,
                    layout=noise_layout,
                    cluster_count=noise_cluster_count,
                    cluster_spread_xy=noise_cluster_spread_xy,
                )
            else:
                noise_pts = _generate_noise_points(
                    rng_noise, int(noise_per_frame), noise_mode,
                    float(x_offset), float(x_offset + length_x),
                    -float(width_y) / 2.0, float(width_y) / 2.0,
                    noise_z_min, noise_z_max, noise_sigma_z,
                    surface_fn=(lambda nx, ny: _compute_surface_and_slope(nx, ny, t)[0])
                    if noise_mode == "surface" else None)
            if noise_pts.shape[0] > 0:
                pts_pub = np.vstack((noise_pts, pts_pub)).astype(np.float32)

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
        if rot_enable or rot_from_wave_enable:
            msg = Float32MultiArray()
            msg.layout.dim = [
                MultiArrayDimension(label="roll_pitch_yaw_deg", size=3, stride=3)
            ]
            msg.data = [float(rot_current[0]), float(rot_current[1]), float(rot_current[2])]
            pub_rot.publish(msg)
        if rot_from_wave_enable:
            msg_h = Float32MultiArray()
            msg_h.layout.dim = [MultiArrayDimension(label="heave_m", size=1, stride=1)]
            msg_h.data = [float(heave_cur)]
            pub_heave.publish(msg_h)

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
