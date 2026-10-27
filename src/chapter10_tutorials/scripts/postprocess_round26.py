#!/usr/bin/env python3
"""第2.6轮（Ochi-Hubble 双峰谱 / 拟合域尺寸边界）后处理。

实验：7 工况 × (5 主 + 4 对照) = 63 格，域 L ∈ {50,45,40,35,30} m
  主序列 area：n_points = 2500·(L/50)²，密度恒定 1.0 点/m²（隔离"域尺寸"单一变量）
  对照组 fix ：n_points = 2500 固定，密度随域缩小而升高（分离"密度效应"）

核心问题：域缩到什么尺寸时拟合精度失效？失效是渐变还是有阈值？

★ 关键统计陷阱：L/λp1 与海况强混淆（工况间 L/λp1 差 8×，工况内仅 1.67×）。
  直接池化会得到**假显著**结论（实测跨工况斜率 t=−7.3，实为海况偏置）。
  故本脚本以**工况内固定效应回归**为主结论，跨工况池化仅作参考。

输出：
  - 精度/速度 vs L 曲线（分工况）
  - 工况内固定效应回归（主结论）
  - 渐变 vs 阈值判定（broken-stick）
  - 面积缩放 vs 固定点数的密度效应对比
  - 健康度（探针有效性、样本数、逐格异常标注）
"""
import csv
import glob
import json
import math
import os
import sys

import numpy as np

# 双峰周期提取与单双峰判定直接复用重建端模块，保证离线分析与在线算法同源
_SRC = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src")
if _SRC not in sys.path:
    sys.path.insert(0, _SRC)


def _load_peak_fns():
    from wave_reconstruction_method_probe_grid import band_peaks, spectral_peaks
    return band_peaks, spectral_peaks


band_peaks, spectral_peaks = _load_peak_fns()

import matplotlib
matplotlib.use("Agg")
from matplotlib import font_manager
import matplotlib.pyplot as plt

_REG = {f.name for f in font_manager.fontManager.ttflist}
for _zh in ("Noto Sans CJK SC", "Noto Sans CJK JP", "WenQuanYi Micro Hei", "AR PL UMing CN"):
    if _zh in _REG:
        plt.rcParams["font.sans-serif"] = [_zh, "DejaVu Sans"]
        plt.rcParams["axes.unicode_minus"] = False
        break

EV = "/home/ouc/catkin_ws/wave_eval"
OUT = os.environ.get("OUT", "/home/ouc/catkin_ws/src/docs/report/20261015_round26_domain_boundary")
PREFIX_BASE = os.environ.get("PREFIX", "r26_20261015_044755")
G = 9.81

# 收敛窗、测量窗（两端各留 50/20 s 余量，避开启动与收尾）
WIN_LO, WIN_HI = 350.0, 880.0

CONDS = {
    "c1": ("Hs4.0@5", 4.0, 5.0),
    "c2": ("Hs4.0@45", 4.0, 45.0),
    "c3": ("Hs4.0@90", 4.0, 90.0),
    "c4": ("Hs0.5@45", 0.5, 45.0),
    "c5": ("Hs1.0@45", 1.0, 45.0),
    "c6": ("Hs2.0@45", 2.0, 45.0),
    "c7": ("Hs3.0@45", 3.0, 45.0),
}
L_ALL = [50, 45, 40, 35, 30]


def load_echo(path, nvals):
    """rosbag echo -p 风格。"""
    if not os.path.exists(path):
        return np.empty((0, nvals + 1))
    out = []
    with open(path) as f:
        for r in csv.reader(f):
            if len(r) < nvals + 3:
                continue
            try:
                out.append([float(r[0]) / 1e9] + [float(v) for v in r[-nvals:]])
            except ValueError:
                continue
    return np.array(out) if out else np.empty((0, nvals + 1))


def load_spectrum_frames(path):
    """读 probe_grid_spectrum.csv → [(t_sec, freqs, S), ...]（全部帧，不筛窗）。

    消息 data = [freqs(n), S(n)]；CSV 里 dim0.label 文本自带逗号（"freq_hz_then_S,n"）
    使该行元数据占 9 个字段（非 8），故按行反推 n=(len(row)-9)/2 并校验。
    """
    if not os.path.exists(path):
        return []
    out = []
    with open(path) as f:
        rows = list(csv.reader(f))
    for r in rows[1:]:
        n = (len(r) - 9) // 2
        if n < 16 or len(r) != 9 + 2 * n:
            continue
        try:
            d = np.array([float(x) for x in r[9 : 9 + 2 * n]])
        except ValueError:
            continue
        try:
            t = float(r[0]) / 1e9
        except ValueError:
            continue
        out.append((t, d[:n], d[n:]))
    return out


# 分析用频带（比运行带 2.5–20 s 宽，以容纳 Hs=4.0 时 Tp2=20.4 s 的涌浪峰）
TP_BAND = (2.0, 45.0)
TP_BAND_OPS = (2.5, 20.0)   # 运行带（zc_min_period / zc_max_period）


def nominal_tp(hs):
    """名义峰周期：Tp1 = 5.1√Hs（风浪），Tp2 = 2·Tp1（涌浪）。"""
    tp1 = 5.1 * math.sqrt(hs)
    return tp1, 2.0 * tp1


# 生成端本轮实际使用的 Ochi-Hubble 参数（与 run_round2_6_domain_sweep.sh 一致）
OCHI_KW = dict(n_comp=10, omega_min_f=0.5, omega_max_f=3.0, seed=42,
               equal_energy=True, frac2=0.35, lam1=1.5, lam2=3.0)


def ochi_line_periods(hs):
    """真实生成端离散分量周期（N=10 等能量）。

    双峰周期误差的主要来源是离散化：实测峰只能落在某条谱线上，故误差上限约等于
    名义峰到最近谱线的距离。直接调用生成端函数以保证与实验完全一致。
    """
    try:
        import importlib.util
        p = os.path.join(_SRC, "wave_irregular_publisher_portable.py")
        spec = importlib.util.spec_from_file_location("_gen_portable", p)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
    except Exception:
        return None
    tp1 = 5.1 * math.sqrt(hs)
    comps = mod.generate_ochi_components(
        hs=hs, tp=tp1, dir_deg=45.0, tp2=2.0 * tp1,
        **OCHI_KW,
    )
    return sorted(float(c[2]) for c in comps)


def quantization_bound(hs):
    """实测 Tp 误差的理论上限：名义峰两侧**相邻谱线**的相对间隔。

    真实场是 N=10 条等能量谱线，实测谱峰只能落在某条谱线（或其泄漏主瓣）上，
    故误差基本由"选中名义峰的那条线、还是它的左右邻居"决定。
    谱线相对 Tp1 的位置与 Hs 无关（Ochi 谱关于 ω_p 自相似），故该上限对所有工况同值。
    """
    lines = ochi_line_periods(hs)
    if not lines:
        return None
    tp1n, tp2n = nominal_tp(hs)
    rel = [t / tp1n for t in lines]
    out = {"lines_abs": lines, "lines_rel_tp1": rel}
    for tag, tn in (("tp1", tp1n), ("tp2", tp2n)):
        k = min(range(len(lines)), key=lambda i: abs(lines[i] - tn))
        out[f"{tag}_line_idx"] = k
        out[f"{tag}_line"] = lines[k]
        out[f"{tag}_line_err"] = 100.0 * (lines[k] / tn - 1.0)
        nb = []
        if k > 0:
            nb.append(100.0 * (lines[k - 1] / tn - 1.0))
        if k + 1 < len(lines):
            nb.append(100.0 * (lines[k + 1] / tn - 1.0))
        if nb:
            out[f"{tag}_bound"] = float(max(abs(v) for v in nb))
    return out


def shift_series(arr, base, lo=WIN_LO, hi=WIN_HI):
    """取窗口内的列值，时间基准 base。"""
    if arr.size == 0:
        return np.empty(0)
    m = (arr[:, 0] - base >= lo) & (arr[:, 0] - base < hi)
    v = arr[m, 1]
    return v[np.isfinite(v)]


def dual_peak_stats(frames, hs, lo=WIN_LO, hi=WIN_HI):
    """逐帧双峰周期提取 → 统计量。

    逐帧（而非先平均谱再取峰）是为了保留帧间离散度，且与在线算法逐帧发布一致。
    split_period 取两名义峰周期的几何平均（Tp1·Tp2 的平方根），仅用一个已知的
    峰间比值常数（2.0），不依赖谱形细节。
    """
    if not frames:
        return None
    t0 = frames[0][0]
    tp1n, tp2n = nominal_tp(hs)
    f_split = 1.0 / math.sqrt(tp1n * tp2n)
    w, sw, vv, nk, w_o, sw_o = [], [], [], [], [], []
    for t, fr, S in frames:
        if not (lo <= t - t0 < hi):
            continue
        b = band_peaks(fr, S, TP_BAND[0], TP_BAND[1], split_period=1.0 / f_split)
        if b is not None:
            w.append(b["tp_wind"])
            sw.append(b["tp_swell"])
        bo = band_peaks(fr, S, TP_BAND_OPS[0], TP_BAND_OPS[1], split_period=1.0 / f_split)
        if bo is not None:
            w_o.append(bo["tp_wind"])
            sw_o.append(bo["tp_swell"])
        r2 = spectral_peaks(fr, S, TP_BAND[0], TP_BAND[1], n_peaks=2)
        if r2 is not None:
            vv.append(r2["valley_ratio"])
            nk.append(r2["n_peaks"])
    if not w:
        return None
    w = np.array(w); sw = np.array(sw)
    d = {
        "tp_wind_med": float(np.median(w)), "tp_swell_med": float(np.median(sw)),
        "tp_wind_iqr": float(np.percentile(w, 75) - np.percentile(w, 25)),
        "tp_swell_iqr": float(np.percentile(sw, 75) - np.percentile(sw, 25)),
        "tp_wind_p10": float(np.percentile(w, 10)), "tp_wind_p90": float(np.percentile(w, 90)),
        "tp_swell_p10": float(np.percentile(sw, 10)), "tp_swell_p90": float(np.percentile(sw, 90)),
        "tp_wind_err": (float(np.median(w)) / tp1n - 1.0) * 100.0,
        "tp_swell_err": (float(np.median(sw)) / tp2n - 1.0) * 100.0,
        "tp_ratio_med": float(np.median(sw)) / float(np.median(w)) if np.median(w) > 0 else float("nan"),
        "tp_n": int(w.size),
    }
    if w_o and sw_o:
        d["tp_wind_ops"] = float(np.median(w_o))
        d["tp_swell_ops"] = float(np.median(sw_o))
        d["tp_wind_ops_err"] = (float(np.median(w_o)) / tp1n - 1.0) * 100.0
        d["tp_swell_ops_err"] = (float(np.median(sw_o)) / tp2n - 1.0) * 100.0
        d["tp_swell_ops_clip"] = bool(float(np.median(sw_o)) >= TP_BAND_OPS[1] * 0.98)
    if vv:
        d["valley_med"] = float(np.median(vv))
        d["dual_rate"] = float(np.mean([1 if k >= 2 else 0 for k in nk]))
    return d


def load_csvlogger(path):
    if not os.path.exists(path):
        return []
    with open(path) as f:
        return list(csv.DictReader(f))


def win_stat(arr, t0, col, lo=WIN_LO, hi=WIN_HI):
    if arr.size == 0:
        return np.empty(0)
    m = (arr[:, 0] - t0 >= lo) & (arr[:, 0] - t0 < hi)
    v = arr[m, col]
    return v[np.isfinite(v)]


def wrap180(d):
    return (d + 180.0) % 360.0 - 180.0


def lam_p1(hs):
    """主峰（风浪）波长 λp1 = g·Tp1²/(2π)，Tp1 = 5.1√Hs。"""
    tp1 = 5.1 * math.sqrt(hs)
    return G * tp1 ** 2 / (2.0 * math.pi)


def collect():
    """读取全部 63 格，返回 (rows, manifest)。"""
    man = {}
    mp = f"{EV}/{PREFIX_BASE}_manifest.csv"
    if os.path.exists(mp):
        for r in csv.DictReader(open(mp)):
            man[r["prefix"]] = r
    rows = []
    for f in sorted(glob.glob(f"{EV}/{PREFIX_BASE}_*_series.csv")):
        base = os.path.basename(f)[: -len("_series.csv")]
        tag = base[len(PREFIX_BASE) + 1:]              # c1_area_L50
        parts = tag.split("_")
        cid, scheme, L = parts[0], parts[1], int(parts[2][1:])
        if cid not in CONDS:
            continue
        name, hs, dir_true = CONDS[cid]
        ser = load_csvlogger(f)
        if not ser:
            continue
        t0 = float(ser[0]["t_sec"])

        pg = load_echo(f"{EV}/{base}_probe_grid.csv".replace("_series", ""), 5)
        pdr = load_echo(f"{EV}/{base}_probe_dir.csv".replace("_series", ""), 7)
        gdir = load_echo(f"{EV}/{base}_grad_dir.csv".replace("_series", ""), 4)
        gst = load_echo(f"{EV}/{base}_grid_stats.csv".replace("_series", ""), 6)
        tim = load_echo(f"{EV}/{base}_timing.csv".replace("_series", ""), 8)

        h = win_stat(pg, t0, 1)          # Hm0
        tp = win_stat(pg, t0, 2)         # Tp_spec
        tm = win_stat(pg, t0, 3)         # Tm_zc
        npr = win_stat(pg, t0, 4)        # n_probes_used
        pd = win_stat(pdr, t0, 1)        # 探针阵列方向
        gd = win_stat(gdir, t0, 1)       # 梯度张量方向
        fill = win_stat(gst, t0, 2)
        used = win_stat(gst, t0, 6)

        # 时域 4σ（时间序列法）：取后 2/3 避开窗口填满期
        ts = np.array([float(x["hs_4sigma_ts_m"]) for x in ser
                       if x.get("hs_4sigma_ts_m") not in ("", "nan")])
        ts = ts[len(ts) // 3:] if ts.size > 3 else np.array([])
        hs_std = np.array([float(x["hs_4sigma_m"]) for x in ser
                           if x.get("hs_4sigma_m") not in ("", "nan")])
        hs_std = hs_std[len(hs_std) // 3:] if hs_std.size > 3 else np.array([])
        # SIG（全点云幅值窗口，Hs = 2·A_sig）与 ZC 上跨零点 H1/3
        sig = np.array([float(x["sig_hs_m"]) for x in ser
                        if x.get("sig_hs_m") not in ("", "nan")])
        sig = sig[len(sig) // 3:] if sig.size > 3 else np.array([])
        zh13 = np.array([float(x["zc_h13_m"]) for x in ser
                         if x.get("zc_h13_m") not in ("", "nan")])
        zh13 = zh13[len(zh13) // 3:] if zh13.size > 3 else np.array([])

        lam = lam_p1(hs)
        r = {
            "cid": cid, "name": name, "hs": hs, "dir_true": dir_true,
            "scheme": scheme, "L": L, "L_over_lam": L / lam, "lam_p1": lam,
            "n_points": int(man.get(base, {}).get("n_points", 0)),
            "density": (int(man.get(base, {}).get("n_points", 0)) / (L * L)) if L else float("nan"),
            # 中位数为主（对偶发低值稳健），均值并记
            "hm0_med": float(np.median(h)) if h.size else float("nan"),
            "hm0_mean": float(np.mean(h)) if h.size else float("nan"),
            "hm0_std": float(np.std(h)) if h.size else float("nan"),
            "hm0_err": (float(np.median(h)) / hs - 1.0) * 100.0 if h.size else float("nan"),
            "tp_med": float(np.median(tp)) if tp.size else float("nan"),
            "tp_err": (float(np.median(tp)) - 5.1 * math.sqrt(hs)) if tp.size else float("nan"),
            "tm_med": float(np.median(tm)) if tm.size else float("nan"),
            "ts_med": float(np.median(ts)) if ts.size else float("nan"),
            "ts_err": (float(np.median(ts)) / hs - 1.0) * 100.0 if ts.size else float("nan"),
            "ss_med": float(np.median(hs_std)) if hs_std.size else float("nan"),
            "ss_err": (float(np.median(hs_std)) / hs - 1.0) * 100.0 if hs_std.size else float("nan"),
            "dir_med": float(np.median(pd)) if pd.size else float("nan"),
            "dir_err": wrap180(float(np.median(pd)) - dir_true) if pd.size else float("nan"),
            "gdir_med": float(np.median(gd)) if gd.size else float("nan"),
            "gdir_err": wrap180(float(np.median(gd)) - (dir_true % 180.0)) if gd.size else float("nan"),
            "probes_used": float(np.median(npr)) if npr.size else float("nan"),
            "fill": float(np.median(fill)) if fill.size else float("nan"),
            "used_pts": float(np.median(used)) if used.size else float("nan"),
            "n_hm0": int(h.size), "n_dir": int(pd.size), "n_ts": int(ts.size),
        }
        # 新增估计量：SIG（Hs=2·A_sig）、ZC 上跨零点 H1/3
        r["sig_med"] = float(np.median(sig)) if sig.size else float("nan")
        r["sig_err"] = (float(np.median(sig)) / hs - 1.0) * 100.0 if sig.size else float("nan")
        r["sig_std"] = float(np.std(sig)) if sig.size else float("nan")
        r["n_sig"] = int(sig.size)
        r["zc13_med"] = float(np.median(zh13)) if zh13.size else float("nan")
        r["zc13_err"] = (float(np.median(zh13)) / hs - 1.0) * 100.0 if zh13.size else float("nan")
        r["zc13_std"] = float(np.std(zh13)) if zh13.size else float("nan")
        r["zc13_bias"] = (float(np.median(zh13)) - float(np.median(ts))) if zh13.size and ts.size else float("nan")
        r["n_zc13"] = int(zh13.size)
        # 双峰谱峰周期（逐帧提取）
        dp = dual_peak_stats(load_spectrum_frames(f"{EV}/{base}_probe_grid_spectrum.csv"), hs)
        if dp:
            r.update(dp)
        # 速度
        if tim.size:
            tt = tim[(tim[:, 0] - t0 >= WIN_LO) & (tim[:, 0] - t0 < WIN_HI)]
            if tt.shape[0] > 3:
                dt = np.diff(tt[:, 0])
                dt = dt[(dt > 0) & (dt < 30)]
                r["analyze_ms"] = float(np.median(tt[:, 1]))
                r["total_ms"] = float(np.median(tt[:, 2]))
                r["fps"] = float(1.0 / np.median(dt)) if dt.size else float("nan")
        rows.append(r)
    return rows, man


def fe_regression(rows, key, min_pts=3, scheme=None):
    """工况内（固定效应）回归：消除工况间海况偏置后，估 L/λp1 的影响。

    scheme="area" 只用作密度恒定的主序列（隔离"域尺寸"单一变量），是主结论；
    scheme=None 用全部格（含 fix 对照组，密度随域变化），仅作参考。

    返回 (斜率, R², t, n)。直接池化会因工况间海况混淆得到假显著。
    """
    xs, ys = [], []
    for cid in sorted({r["cid"] for r in rows}):
        g = [r for r in rows if r["cid"] == cid
             and (scheme is None or r["scheme"] == scheme)
             and np.isfinite(r.get(key, np.nan))]
        if len(g) < min_pts:
            continue
        xm = np.mean([r["L_over_lam"] for r in g])
        ym = np.mean([r[key] for r in g])
        for r in g:
            xs.append(r["L_over_lam"] - xm)
            ys.append(r[key] - ym)
    if len(xs) < 5:
        return float("nan"), float("nan"), float("nan"), len(xs)
    X = np.column_stack([xs, np.ones(len(xs))])
    y = np.array(ys)
    coef, *_ = np.linalg.lstsq(X, y, rcond=None)
    pred = X @ coef
    ss = float(((y - pred) ** 2).sum())
    tot = float(((y - y.mean()) ** 2).sum())
    r2 = 1.0 - ss / tot if tot > 0 else float("nan")
    se = math.sqrt((ss / max(1, len(y) - 2)) * np.linalg.inv(X.T @ X)[0, 0])
    t = coef[0] / se if se > 0 else float("nan")
    return float(coef[0]), r2, float(t), len(xs)


def broken_stick(x, y):
    """两段折线（连续约束）最小二乘拟合，返回 (断点, sse, 斜率1, 斜率2)。

    用于"渐变 vs 阈值"判定：若折线显著优于直线 ⇒ 存在阈值。
    """
    x = np.asarray(x, float); y = np.asarray(y, float)
    ok = np.isfinite(x) & np.isfinite(y)
    x, y = x[ok], y[ok]
    if x.size < 6:
        return None
    order = np.argsort(x); x, y = x[order], y[order]
    best = None
    for i in range(2, x.size - 2):
        xb = x[i]
        d1 = np.where(x <= xb, x - xb, 0.0)          # 左段：负余量
        d2 = np.where(x > xb, x - xb, 0.0)           # 右段：正余量
        X = np.column_stack([d1, d2, np.ones(x.size)])
        try:
            coef, *_ = np.linalg.lstsq(X, y, rcond=None)
        except np.linalg.LinAlgError:
            continue
        sse = float(((y - X @ coef) ** 2).sum())
        if best is None or sse < best[1]:
            best = (xb, sse, float(coef[0]), float(coef[1]))
    return best


def sinc(x):
    return 1.0 if abs(x) < 1e-9 else math.sin(x) / x


def spatial_suppression(ratio, w1=0.65, w2=0.35, k2=4.0):
    """双分量有限孔径空间方差抑制预测（%）——含涌浪峰的**上界**估计。

    1D 平面波在长度 L 的窗内做空间平均，窗均值的方差占真方差比为 sinc²(kL/2)
    = sinc²(πL/λ)，故空间样本方差的期望 = σ²[1 − sinc²(πL/λ)]。
    双分量按能量加权：风浪(1−frac2, λp1) + 涌浪(frac2, λp2 = 4λp1)。
    两分量均按单色处理 ⇒ 系统性高估抑制（实测为下界方向），故称上界。
    """
    return _suppress(ratio, w1, w2, k2)


def spatial_suppression_1c(ratio):
    """单分量（仅风浪峰）有限孔径抑制预测（%）——实测最佳拟合形式。"""
    return _suppress(ratio, 1.0, 0.0, 4.0)


def _suppress(ratio, w1, w2, k2):
    s1 = sinc(math.pi * ratio) ** 2
    s2 = sinc(math.pi * ratio / k2) ** 2
    v = w1 * (1.0 - s1) + w2 * (1.0 - s2)
    return 100.0 * (math.sqrt(max(v, 1e-12)) - 1.0)


def spatial_bias_model(ratio):
    """兼容旧调用。"""
    return spatial_suppression_1c(ratio)


def empirical_threshold(rows, key="ss_err", targets=(-5.0, -10.0, -20.0), sch="area"):
    """实测域尺寸判据：对 (L/λp1, 指标) 池化散点做单调化插值，求跨阈值点。

    以实测交点为准；理论式（spatial_suppression）作为交叉验证。
    """
    g = [r for r in rows if r["scheme"] == sch and np.isfinite(r.get(key, np.nan))]
    x = np.array([r["L_over_lam"] for r in g])
    y = np.array([r[key] for r in g])
    o = np.argsort(x); x, y = x[o], y[o]
    out = {}
    for t in targets:
        idx = np.where(y >= t)[0]
        if len(idx) == 0:
            out[t] = float("nan")
        elif idx[0] == 0:
            out[t] = float(x[0])
        else:
            a, b = idx[0] - 1, idx[0]
            out[t] = float(x[a] + (t - y[a]) * (x[b] - x[a]) / (y[b] - y[a]))
    return out


def model_threshold(fn, targets=(-5.0, -10.0, -20.0)):
    xs = np.linspace(0.02, 12.0, 20000)
    ys = np.array([fn(v) for v in xs])
    return {t: float(xs[int(np.argmax(ys >= t))]) for t in targets}


def delta_table(rows, key, sch="area"):
    """直接灵敏度：每个工况 L=50 → L=30 的绝对变化。

    比回归斜率更直观地回答"域缩小 50→30 m 精度变了多少"。
    """
    out = []
    for cid in sorted(CONDS):
        g = {r["L"]: r for r in rows if r["cid"] == cid and r["scheme"] == sch
             and np.isfinite(r.get(key, np.nan))}
        out.append((cid, g.get(50, {}).get(key, float("nan")),
                    g.get(30, {}).get(key, float("nan"))))
    return out


def within_cond_slopes(rows, key, sch="area"):
    """分工况的 (斜率 per unit L/λp1, 该工况 L/λp1 跨度)。用于展示曲率。"""
    res = []
    for cid in sorted(CONDS):
        g = sorted([r for r in rows if r["cid"] == cid and r["scheme"] == sch
                    and np.isfinite(r.get(key, np.nan))], key=lambda r: r["L_over_lam"])
        if len(g) < 4:
            continue
        x = np.array([r["L_over_lam"] for r in g]); y = np.array([r[key] for r in g])
        X = np.column_stack([x, np.ones(len(x))])
        coef, *_ = np.linalg.lstsq(X, y, rcond=None)
        res.append((cid, float(coef[0]), float(x.max() - x.min())))
    return res


def main():
    os.makedirs(OUT, exist_ok=True)
    rows, man = collect()
    if not rows:
        print("未找到数据：", f"{EV}/{PREFIX_BASE}_*_series.csv")
        return 1
    print(f"读取 {len(rows)} 格 / 预期 63")

    # ── 保存逐格统计 ──
    keys = ["cid", "name", "hs", "dir_true", "scheme", "L", "n_points", "density",
            "L_over_lam", "lam_p1", "hm0_med", "hm0_err", "hm0_std", "tp_med", "tp_err",
            "tm_med", "ts_med", "ts_err", "ss_med", "ss_err", "dir_med", "dir_err",
            "gdir_err", "probes_used", "fill", "used_pts", "n_hm0", "n_dir", "n_ts",
            "sig_med", "sig_err", "sig_std", "n_sig",
            "zc13_med", "zc13_err", "zc13_std", "zc13_bias", "n_zc13",
            "tp_wind_med", "tp_wind_err", "tp_wind_iqr", "tp_wind_p10", "tp_wind_p90",
            "tp_swell_med", "tp_swell_err", "tp_swell_iqr", "tp_swell_p10", "tp_swell_p90",
            "tp_ratio_med", "tp_n", "valley_med", "dual_rate",
            "tp_wind_ops", "tp_swell_ops", "tp_wind_ops_err", "tp_swell_ops_err",
            "tp_swell_ops_clip",
            "analyze_ms", "total_ms", "fps"]
    with open(f"{OUT}/seastate_stats.csv", "w", newline="") as fp:
        w = csv.DictWriter(fp, fieldnames=keys, extrasaction="ignore")
        w.writeheader(); w.writerows(rows)
    json.dump(rows, open(f"{OUT}/stats.json", "w"), indent=1)

    # ── 主结论：工况内固定效应回归 ──
    metrics = [("hm0_err", "集合谱 Hm0 相对误差 (%)"),
               ("ts_err", "时域 4σ 相对误差 (%)"),
               ("ss_err", "空间 4σ 相对误差 (%)"),
               ("sig_err", "SIG 2·A_sig 相对误差 (%)"),
               ("zc13_err", "ZC 上跨零点 H1/3 相对误差 (%)"),
               ("tp_wind_err", "风浪峰 Tp1 相对误差 (%)"),
               ("tp_swell_err", "涌浪峰 Tp2 相对误差 (%)"),
               ("dir_err", "探针阵列波向误差 (°)"),
               ("gdir_err", "梯度张量波向误差 (°)"),
               ("tp_err", "argmax Tp 绝对误差 (s)")]
    fe = {}
    print()
    print("=" * 96)
    print("工况内（固定效应）回归 —— 主结论。主序列 area（密度恒定，隔离域尺寸）为主；")
    print("全部 63 格（含 fix 对照组，密度随域变化）为参考。")
    print("=" * 96)
    print(f"{'指标':<26s} {'area斜率':>10s} {'R²':>7s} {'t':>7s} {'n':>4s}  "
          f"{'全格斜率':>10s} {'t':>7s} {'n':>4s}  判定")
    for k, lab in metrics:
        sl, r2, t, n = fe_regression(rows, k, scheme="area")
        sa, ra, ta, na = fe_regression(rows, k)
        fe[k] = {"slope": sl, "r2": r2, "t": t, "n": n,
                 "slope_all": sa, "t_all": ta, "n_all": na,
                 "significant": bool(np.isfinite(t) and abs(t) > 2.0)}
        verdict = "显著" if fe[k]["significant"] else "不显著"
        print(f"{lab:<26s} {sl:>+10.3f} {r2:>7.3f} {t:>+7.1f} {n:>4d}  "
              f"{sa:>+10.3f} {ta:>+7.1f} {na:>4d}  {verdict}")

    # 跨工况池化（仅参考，含混淆）
    print()
    print("跨工况池化回归（★含海况混淆，仅作对照，勿作为结论）")
    for k, lab in metrics:
        g = [r for r in rows if np.isfinite(r.get(k, np.nan))]
        if len(g) < 5:
            continue
        X = np.column_stack([[r["L_over_lam"] for r in g], np.ones(len(g))])
        y = np.array([r[k] for r in g])
        coef, *_ = np.linalg.lstsq(X, y, rcond=None)
        pred = X @ coef
        ss = float(((y - pred) ** 2).sum())
        r2 = 1 - ss / float(((y - y.mean()) ** 2).sum())
        se = math.sqrt((ss / (len(y) - 2)) * np.linalg.inv(X.T @ X)[0, 0])
        print(f"  {lab:<26s} 斜率{coef[0]:>+8.3f}  R²={r2:.3f}  t={coef[0]/se:>+6.1f}")

    json.dump(fe, open(f"{OUT}/fe_regression.json", "w"), indent=1)

    # ── 渐变 vs 阈值 ──
    print()
    print("=" * 78)
    print("渐变 vs 阈值判定（broken-stick vs 直线，池化于 L/λp1；仅参考）")
    print("=" * 78)
    bs = {}
    for k, lab in metrics:
        g = [r for r in rows if np.isfinite(r.get(k, np.nan))]
        if len(g) < 6:
            continue
        x = np.array([r["L_over_lam"] for r in g]); y = np.array([r[k] for r in g])
        X = np.column_stack([x, np.ones(len(x))])
        coef, *_ = np.linalg.lstsq(X, y, rcond=None)
        sse1 = float(((y - X @ coef) ** 2).sum())
        r = broken_stick(x, y)
        if r is None:
            continue
        xb, sse2, s1, s2 = r
        n = len(x)
        F = ((sse1 - sse2) / 1) / (sse2 / (n - 4)) if sse2 > 0 else float("inf")
        bs[k] = {"break": xb, "sse_lin": sse1, "sse_bs": sse2, "F": F,
                 "slope_l": s1, "slope_r": s2}
        print(f"  {lab:<26s} 断点 L/λp1={xb:.3f}  F={F:6.1f}  "
              f"斜率 {s1:+.3f} → {s2:+.3f}  (F>3.9 才在 p<0.05 显著)")
    json.dump(bs, open(f"{OUT}/broken_stick.json", "w"), indent=1)

    # ── 直接灵敏度：域 50 → 30 m 的绝对变化（area 方案）──
    print()
    print("=" * 78)
    print("直接灵敏度：域 L=50 m → 30 m 的绝对变化（area 方案，逐工况）")
    print("=" * 78)
    print(f"{'指标':<26s}" + "".join(f"{CONDS[c][0]:>11s}" for c in sorted(CONDS)))
    for k, lab in metrics:
        dt = delta_table(rows, k)
        print(f"{lab:<26s}" + "".join(f"{b - a:>+11.2f}" for _, a, b in dt))

    # ── 空间 4σ 的有限孔径理论核对 ──
    print()
    print("=" * 78)
    print("空间 4σ 有限孔径抑制：实测 vs 零参数理论")
    print("=" * 78)
    g = sorted([r for r in rows if r["scheme"] == "area" and np.isfinite(r["ss_err"])],
               key=lambda r: r["L_over_lam"])
    for r in g[::4] + g[-1:]:
        print(f"  L/λp1={r['L_over_lam']:>6.3f}  实测{r['ss_err']:>+8.2f}%  "
              f"单分量{spatial_suppression_1c(r['L_over_lam']):>+8.2f}%  "
              f"双分量{spatial_suppression(r['L_over_lam']):>+8.2f}%   ({r['name']} L={r['L']})")
    x = np.array([r["L_over_lam"] for r in g]); y = np.array([r["ss_err"] for r in g])
    for _f, _nm in ((spatial_suppression_1c, "单分量"), (spatial_suppression, "双分量")):
        yp = np.array([_f(v) for v in x])
        print(f"  {_nm}理论 R² = {1 - ((y - yp) ** 2).sum() / ((y - y.mean()) ** 2).sum():.3f}")

    # ── 陡峭度分工况对比：证明空间 4σ 的曲率真实存在而非混淆 ──
    print()
    print("空间 4σ 分工况斜率（per unit L/λp1）与各自跨度 —— 曲率检验")
    for cid, sl, sp in within_cond_slopes(rows, "ss_err"):
        print(f"  {CONDS[cid][0]:<10s} 斜率{sl:>+9.2f}  跨度 Δ(L/λp1)={sp:.3f}")

    # ── 图 6：有限孔径抑制理论（报告核心图）──
    _cm = plt.get_cmap("viridis")
    fig, (ax6, ax7) = plt.subplots(1, 2, figsize=(13.4, 4.9))
    xm = np.linspace(0.08, 2.6, 500)
    ax6.plot(xm, [spatial_suppression_1c(v) for v in xm], "k-", lw=1.8,
             label="零参数理论(风浪单分量)  $100(\\sqrt{1-\\mathrm{sinc}^2\\pi x}-1)$")
    ax6.plot(xm, [spatial_suppression(v) for v in xm], "k--", lw=1.3, alpha=0.7,
             label="零参数理论(含涌浪峰，上界)")
    for _i, _cid in enumerate(sorted(CONDS)):
        _g = [r for r in g if r["cid"] == _cid]
        ax6.plot([r["L_over_lam"] for r in _g], [r["ss_err"] for r in _g], "o",
                 ms=5, color=_cm(_i / 6.0), label=CONDS[_cid][0])
    ax6.set_xlim(0, 2.6); ax6.set_ylim(-80, 5)
    ax6.axhline(0, color="k", lw=0.8, alpha=0.4)
    ax6.set_xlabel("L / λp1  （λp1 = 风浪主峰波长 g·Tp1²/2π，Tp1 = 5.1√Hs）")
    ax6.set_ylabel("空间 4σ 相对误差 (%)")
    ax6.set_title("空间 4σ 偏差 = 有限孔径空间方差抑制")
    ax6.grid(alpha=0.3); ax6.legend(fontsize=6.5, loc="lower right")

    xs = np.linspace(0.05, 6.0, 6000)
    ys = np.array([spatial_suppression(v) for v in xs])
    thr_emp = empirical_threshold(rows)
    thr_th = model_threshold(spatial_suppression)
    ax7.plot(xs, ys, "k-", lw=1.8, label="零参理论(双分量)")
    ax7.plot([r["L_over_lam"] for r in g], [r["ss_err"] for r in g], "o", ms=3.5,
             color="0.45", label="实测散点")
    for _i, _t in enumerate((5.0, 10.0, 20.0)):
        _c = ("tab:green", "tab:orange", "tab:red")[_i]
        ax7.axhline(-_t, color=_c, ls="--", lw=1.0)
        ax7.axvline(thr_emp[-_t], color=_c, ls=":", lw=1.1)
        ax7.annotate(f"|偏差|<{_t:.0f}%\n实测需 L/λp1 ≥ {thr_emp[-_t]:.2f}\n"
                     f"(理论 {thr_th[-_t]:.2f})",
                     (thr_emp[-_t], -_t), textcoords="offset points",
                     xytext=(10, 5), fontsize=7.5, color=_c)
    ax7.set_xlim(0, 3.0); ax7.set_ylim(-70, 3)
    ax7.set_xlabel("L / λp1"); ax7.set_ylabel("空间 4σ 相对误差 (%)")
    ax7.set_title("域尺寸判据（渐变，无阈值）—— 实测交点 + 零参理论")
    ax7.grid(alpha=0.3); ax7.legend(fontsize=7, loc="lower right")
    fig.tight_layout(); fig.savefig(f"{OUT}/r26_aperture_theory.png", dpi=130); plt.close(fig)
    json.dump({"empirical": {str(k): v for k, v in thr_emp.items()},
               "theory_2c": {str(k): v for k, v in thr_th.items()},
               "theory_1c": {str(k): v for k, v in model_threshold(spatial_suppression_1c).items()}},
              open(f"{OUT}/aperture_thresholds.json", "w"), indent=1)
    print()
    print("=" * 78)
    print("拟合域尺寸判据（空间统计法专用；渐变，无阈值）")
    print("=" * 78)
    print(f"{'精度目标':<14s}{'实测 L/λp1':>12s}{'理论(双分量)':>14s}{'理论(单分量)':>14s}")
    thr_1c = model_threshold(spatial_suppression_1c)
    for _t in (5.0, 10.0, 20.0):
        print(f"{'|偏差| < '+str(int(_t))+'%':<14s}{thr_emp[-_t]:>12.2f}"
              f"{thr_th[-_t]:>14.2f}{thr_1c[-_t]:>14.2f}")
    print(f"  折算：Hs=4.0（λp1=162 m）下 10% 判据 ⇔ L ≳ {thr_emp[-10.0]*162.4:.0f} m；"
          f"Hs=0.5（λp1=20 m）⇔ L ≳ {thr_emp[-10.0]*20.3:.0f} m")

    # ── 图 1：精度 vs L（分工况，area 方案）──
    fig, axes = plt.subplots(2, 3, figsize=(16, 8.5))
    panels = [("hm0_err", "集合谱 Hm0 相对误差 (%)"),
              ("ts_err", "时域 4σ 相对误差 (%)"),
              ("ss_err", "空间 4σ 相对误差 (%)"),
              ("dir_err", "探针阵列波向误差 (°)"),
              ("gdir_err", "梯度张量波向误差 (°)"),
              ("tp_err", "Tp 绝对误差 (s)")]
    cmap = plt.get_cmap("viridis")
    for ax, (k, lab) in zip(axes.ravel(), panels):
        for i, cid in enumerate(sorted(CONDS)):
            g = [r for r in rows if r["cid"] == cid and r["scheme"] == "area"]
            g.sort(key=lambda r: r["L"])
            if not g:
                continue
            y = [r.get(k, np.nan) for r in g]
            ax.plot([r["L"] for r in g], y, "o-", ms=4, lw=1.2,
                    color=cmap(i / 6.0), label=CONDS[cid][0])
        ax.axhline(0, color="k", lw=0.8, alpha=0.4)
        ax.set_xlabel("拟合域边长 L (m)"); ax.set_ylabel(lab)
        ax.grid(alpha=0.3); ax.invert_xaxis()
    axes[0, 0].legend(fontsize=6.5, ncol=2)
    fig.suptitle("第2.6轮 精度 vs 拟合域尺寸（面积缩放，密度恒定 1.0 点/m²；Ochi-Hubble 双峰）")
    fig.tight_layout(); fig.savefig(f"{OUT}/r26_acc_vs_L.png", dpi=130); plt.close(fig)

    # ── 图 2：精度 vs L/λp1（看是否归一化塌缩）──
    fig, axes = plt.subplots(1, 3, figsize=(16, 4.6))
    for ax, (k, lab) in zip(axes, [("hm0_err", "Hm0 误差 (%)"),
                                   ("ts_err", "时域 4σ 误差 (%)"),
                                   ("dir_err", "波向误差 (°)")]):
        for i, cid in enumerate(sorted(CONDS)):
            g = [r for r in rows if r["cid"] == cid and r["scheme"] == "area"
                 and np.isfinite(r.get(k, np.nan))]
            g.sort(key=lambda r: r["L_over_lam"])
            if not g:
                continue
            ax.plot([r["L_over_lam"] for r in g], [r.get(k, np.nan) for r in g],
                    "o-", ms=4, lw=1.2, color=cmap(i / 6.0), label=CONDS[cid][0])
        ax.axhline(0, color="k", lw=0.8, alpha=0.4)
        ax.axvline(1.0, color="r", ls="--", lw=1.0, alpha=0.6, label="L/λp1 = 1")
        ax.set_xlabel("L / λp1"); ax.set_ylabel(lab)
        ax.grid(alpha=0.3)
    axes[0].legend(fontsize=6.5)
    fig.suptitle("第2.6轮 精度 vs 无量纲孔径 L/λp1（若塌缩到一条 ⇒ 判据普适）")
    fig.tight_layout(); fig.savefig(f"{OUT}/r26_acc_vs_ratio.png", dpi=130); plt.close(fig)

    # ── 图 3：面积缩放 vs 固定点数（密度效应）──
    fig, axes = plt.subplots(1, 3, figsize=(16, 4.6))
    cids_ctrl = [c for c in sorted(CONDS) if any(
        r["scheme"] == "fix" and r["cid"] == c for r in rows)]
    for ax, (k, lab) in zip(axes, [("hm0_err", "Hm0 误差 (%)"),
                                   ("ts_err", "时域 4σ 误差 (%)"),
                                   ("dir_err", "波向误差 (°)")]):
        for i, cid in enumerate(cids_ctrl):
            for sch, mk, ls in (("area", "o", "-"), ("fix", "s", "--")):
                g = [r for r in rows if r["cid"] == cid and r["scheme"] == sch]
                g.sort(key=lambda r: r["L"])
                if not g:
                    continue
                ax.plot([r["L"] for r in g], [r.get(k, np.nan) for r in g],
                        mk + ls, ms=4, lw=1.1, color=cmap(i / max(1, len(cids_ctrl) - 1)),
                        label=f"{CONDS[cid][0]} {sch}")
        ax.axhline(0, color="k", lw=0.8, alpha=0.4)
        ax.set_xlabel("拟合域边长 L (m)"); ax.set_ylabel(lab)
        ax.grid(alpha=0.3); ax.invert_xaxis()
    axes[0].legend(fontsize=5.5, ncol=2)
    fig.suptitle("第2.6轮 密度效应对照：area（密度恒定）vs fix（2500 点固定）")
    fig.tight_layout(); fig.savefig(f"{OUT}/r26_density_ctrl.png", dpi=130); plt.close(fig)

    # ── 图 4：速度 vs L ──
    fig, axes = plt.subplots(1, 3, figsize=(16, 4.6))
    for ax, (k, lab) in zip(axes, [("analyze_ms", "analyze_ms (ms)"),
                                   ("total_ms", "total_ms (ms)"),
                                   ("fps", "帧率 (Hz)")]):
        for i, cid in enumerate(sorted(CONDS)):
            g = [r for r in rows if r["cid"] == cid and r["scheme"] == "area"
                 and np.isfinite(r.get(k, np.nan))]
            g.sort(key=lambda r: r["L"])
            if not g:
                continue
            ax.plot([r["L"] for r in g], [r[k] for r in g], "o-", ms=4, lw=1.2,
                    color=cmap(i / 6.0), label=CONDS[cid][0])
        ax.set_xlabel("拟合域边长 L (m)"); ax.set_ylabel(lab)
        ax.grid(alpha=0.3); ax.invert_xaxis()
    axes[0].legend(fontsize=6.5, ncol=2)
    fig.suptitle("第2.6轮 计算速度 vs 拟合域尺寸")
    fig.tight_layout(); fig.savefig(f"{OUT}/r26_speed_vs_L.png", dpi=130); plt.close(fig)

    # ── 图 5：健康度 ──
    fig, axes = plt.subplots(1, 3, figsize=(16, 4.6))
    for ax, (k, lab, ref) in zip(axes, [("probes_used", "有效探针数", 144),
                                        ("used_pts", "网格有效点数", None),
                                        ("hm0_std", "Hm0 标准差 (m)", None)]):
        for i, cid in enumerate(sorted(CONDS)):
            g = [r for r in rows if r["cid"] == cid and r["scheme"] == "area"
                 and np.isfinite(r.get(k, np.nan))]
            g.sort(key=lambda r: r["L"])
            if not g:
                continue
            ax.plot([r["L"] for r in g], [r[k] for r in g], "o-", ms=4, lw=1.2,
                    color=cmap(i / 6.0), label=CONDS[cid][0])
        if ref:
            ax.axhline(ref, color="r", ls="--", lw=1.0, label=f"满格 {ref}")
        ax.set_xlabel("拟合域边长 L (m)"); ax.set_ylabel(lab)
        ax.grid(alpha=0.3); ax.invert_xaxis()
    axes[0].legend(fontsize=6.5, ncol=2)
    fig.suptitle("第2.6轮 健康度（探针有效性 / 点数 / 估计方差）")
    fig.tight_layout(); fig.savefig(f"{OUT}/r26_health.png", dpi=130); plt.close(fig)

    # ── 图 7：六种波高估计量对比 + 域敏感度排序（新增）──
    hest = [("hm0_err", "集合谱 Hm0"), ("ts_err", "时域 4σ"),
            ("zc13_err", "ZC 上跨零点 H1/3"), ("ss_err", "空间 4σ"),
            ("sig_err", "SIG 2·A_sig")]
    fig, (axa, axb) = plt.subplots(1, 2, figsize=(14, 5))
    for i, (k, lab) in enumerate(hest):
        v = np.array([r[k] for r in rows
                      if r["scheme"] == "area" and np.isfinite(r.get(k, np.nan))])
        axa.boxplot([v], positions=[i], widths=0.55, showfliers=True,
                    patch_artist=True,
                    boxprops=dict(facecolor=cmap(i / 5.0), alpha=0.55))
        axa.text(i, np.median(v), f" {np.median(v):+.1f}%", va="center", fontsize=8)
    axa.axhline(0, color="k", lw=0.9)
    for y, c, t in ((10, "r", "±10% 通过线"), (-10, "r", None)):
        axa.axhline(y, color=c, ls="--", lw=1.0)
    axa.set_xticks(range(len(hest)))
    axa.set_xticklabels([lab for _, lab in hest], rotation=18, ha="right", fontsize=8)
    axa.set_ylabel("相对误差 (%)")
    axa.set_title("五种波高估计量误差分布（area 35 格）")
    axa.grid(alpha=0.3, axis="y")

    labels = [lab for _, lab in hest]
    slopes = [fe[k]["slope"] for k, _ in hest]
    ts_ = [fe[k]["t"] for k, _ in hest]
    cols = ["tab:red" if abs(t) > 2 else "0.6" for t in ts_]
    axb.barh(range(len(hest)), slopes, color=cols)
    for i, (s, t) in enumerate(zip(slopes, ts_)):
        axb.text(s, i, f"  t={t:+.1f}", va="center", fontsize=8)
    axb.set_yticks(range(len(hest)))
    axb.set_yticklabels(labels, fontsize=8)
    axb.axvline(0, color="k", lw=0.9)
    axb.set_xlabel("工况内 FE 斜率 (% 每单位 L/λp1)")
    axb.set_title("域敏感度：红=显著(|t|>2)，灰=不显著")
    axb.grid(alpha=0.3, axis="x")
    fig.tight_layout(); fig.savefig(f"{OUT}/r26_height_estimators.png", dpi=130); plt.close(fig)

    # ── 图 8：SIG 偏差分解（口径常数 × 孔径因子）──
    pairs = [(r["ss_med"], r["sig_med"]) for r in rows
             if r["scheme"] == "area" and np.isfinite(r.get("ss_med", np.nan))
             and np.isfinite(r.get("sig_med", np.nan)) and r["ss_med"] > 0]
    if pairs:
        xs = np.array([p[0] for p in pairs]); ys = np.array([p[1] for p in pairs])
        q = ys / xs
        fig, (axq, axr) = plt.subplots(1, 2, figsize=(13, 4.8))
        axq.plot(xs, ys, "o", ms=5, color="tab:purple")
        xr = np.linspace(0, xs.max() * 1.05, 50)
        axq.plot(xr, np.median(q) * xr, "k-", lw=1.6,
                 label=f"SIG = {np.median(q):.3f} × 空间4σ")
        axq.set_xlabel("空间 4σ 估计 Hs (m)"); axq.set_ylabel("SIG 2·A_sig 估计 Hs (m)")
        axq.set_title("SIG 与空间 4σ 完全共线 ⇒ 同一（空间类）机制")
        axq.grid(alpha=0.3); axq.legend(fontsize=9)
        axr.hist(q, bins=12, color="tab:purple", alpha=0.75)
        axr.axvline(np.median(q), color="k", lw=1.6,
                    label=f"中位 {np.median(q):.3f}（偏置 {(np.median(q)-1)*100:+.1f}%）")
        axr.set_xlabel("SIG / 空间4σ"); axr.set_ylabel("格数")
        axr.set_title(f"口径常数与海况/域尺寸无关（std={q.std():.4f}）")
        axr.grid(alpha=0.3); axr.legend(fontsize=9)
        fig.tight_layout(); fig.savefig(f"{OUT}/r26_sig_decomposition.png", dpi=130)
        plt.close(fig)

    # ── 图 9：双峰周期 vs 域尺寸 + 谱线量化误差（新增）──
    fig, axes = plt.subplots(1, 3, figsize=(16.5, 4.8))
    for i, cid in enumerate(sorted(CONDS)):
        g = sorted([r for r in rows if r["cid"] == cid and r["scheme"] == "area"],
                   key=lambda r: r["L"])
        if not g or not np.isfinite(g[0].get("tp_wind_med", np.nan)):
            continue
        tp1n, tp2n = nominal_tp(g[0]["hs"])
        axes[0].plot([r["L"] for r in g], [r["tp_wind_med"] for r in g], "o-", ms=4,
                     lw=1.2, color=cmap(i / 6.0), label=f"{g[0]['name']} Tp1")
        axes[1].plot([r["L"] for r in g], [r["tp_swell_med"] for r in g], "s-", ms=4,
                     lw=1.2, color=cmap(i / 6.0), label=f"{g[0]['name']}")
        axes[2].plot([r["L_over_lam"] for r in g], [r["tp_wind_err"] for r in g], "o-",
                     ms=4, lw=1.2, color=cmap(i / 6.0), label="Tp1 风浪")
        axes[2].plot([r["L_over_lam"] for r in g], [r["tp_swell_err"] for r in g], "s--",
                     ms=4, lw=1.2, color=cmap(i / 6.0), alpha=0.6)
    axes[0].set_ylabel("风浪峰周期 Tp1 (s)"); axes[0].set_title("风浪峰 Tp1 vs 域尺寸")
    axes[1].set_ylabel("涌浪峰周期 Tp2 (s)"); axes[1].set_title("涌浪峰 Tp2 vs 域尺寸")
    axes[2].axhline(0, color="k", lw=0.9)
    axes[2].axhline(10, color="r", ls="--", lw=1.0)
    axes[2].axhline(-10, color="r", ls="--", lw=1.0)
    axes[2].set_ylabel("相对误差 (%)")
    axes[2].set_title("双峰周期误差 vs L/λp1（实线 Tp1，虚线 Tp2）")
    for ax_ in axes:
        ax_.set_xlabel("拟合域边长 L (m)" if ax_ is not axes[2] else "L / λp1")
        ax_.grid(alpha=0.3)
        if ax_ is not axes[2]:
            ax_.invert_xaxis()
    axes[0].legend(fontsize=6, ncol=2)
    fig.suptitle("双峰谱两个谱峰周期分别提取（分带取峰；split = √(Tp1·Tp2)）")
    fig.tight_layout(); fig.savefig(f"{OUT}/r26_dual_peak_period.png", dpi=130)
    plt.close(fig)

    # ── 双峰谱峰周期：分带提取结果与量化误差 ──
    print()
    print("=" * 96)
    print("双峰谱两个谱峰周期（分带取峰，split=√(Tp1·Tp2)）—— L=50 m 逐工况")
    print("=" * 96)
    print(f"{'工况':<10s}{'Hs':>5s}{'Tp1名':>8s}{'Tp1实测':>9s}{'误差%':>8s}"
          f"{'Tp2名':>8s}{'Tp2实测':>9s}{'误差%':>8s}{'Tp2/Tp1':>9s}{'谷比':>8s}{'双峰率':>8s}")
    for cid in sorted(CONDS):
        g = [r for r in rows if r["cid"] == cid and r["scheme"] == "area" and r["L"] == 50]
        if not g or not np.isfinite(g[0].get("tp_wind_med", np.nan)):
            continue
        r = g[0]
        tp1n, tp2n = nominal_tp(r["hs"])
        print(f"{r['name']:<10s}{r['hs']:>5.1f}{tp1n:>8.2f}{r['tp_wind_med']:>9.2f}"
              f"{r['tp_wind_err']:>+8.1f}{tp2n:>8.2f}{r['tp_swell_med']:>9.2f}"
              f"{r['tp_swell_err']:>+8.1f}{r['tp_ratio_med']:>9.3f}"
              f"{r.get('valley_med', float('nan')):>8.3f}{r.get('dual_rate', float('nan')):>8.2f}")
    A = [r for r in rows if r["scheme"] == "area"]
    for k, lab in (("tp_wind_err", "风浪峰 Tp1"), ("tp_swell_err", "涌浪峰 Tp2")):
        v = np.array([r[k] for r in A if np.isfinite(r.get(k, np.nan))])
        print(f"  {lab} 35 格：中位{np.median(v):+.2f}%  范围[{v.min():+.2f}%, {v.max():+.2f}%]  "
              f"|误差|≤5% 占比 {100*np.mean(np.abs(v) <= 5):.0f}%  "
              f"|误差|≤10% 占比 {100*np.mean(np.abs(v) <= 10):.0f}%")

    # ── 双峰周期的误差上限：N=10 离散化（与域尺寸无关）──
    print()
    print("双峰周期误差上限 = 相邻谱线间隔（N=10 等能量离散，Ochi 谱关于 ω_p 自相似）")
    qb = {}
    for cid in sorted(CONDS):
        g = [r for r in rows if r["cid"] == cid and r["scheme"] == "area" and r["L"] == 50]
        if not g:
            continue
        hs = g[0]["hs"]
        if hs not in qb:
            qb[hs] = quantization_bound(hs)
    q0 = next((v for v in qb.values() if v), None)
    if q0:
        print("  谱线相对 Tp1 的位置（与 Hs 无关）: "
              + " ".join(f"{v:.3f}" for v in q0["lines_rel_tp1"]))
    print(f"{'工况':<10s}{'Hs':>5s}{'Tp1落线':>9s}{'落线误差%':>10s}{'上限±%':>8s}"
          f"{'实测Tp1%':>10s}{'Tp2落线':>9s}{'落线误差%':>10s}{'上限±%':>8s}{'实测Tp2%':>10s}")
    for cid in sorted(CONDS):
        g = [r for r in rows if r["cid"] == cid and r["scheme"] == "area" and r["L"] == 50]
        if not g:
            continue
        r50 = g[0]
        q = qb.get(r50["hs"])
        if not q:
            continue
        print(f"{r50['name']:<10s}{r50['hs']:>5.1f}{q['tp1_line']:>9.2f}{q['tp1_line_err']:>+10.1f}"
              f"{q['tp1_bound']:>8.1f}{r50.get('tp_wind_err', float('nan')):>+10.1f}"
              f"{q['tp2_line']:>9.2f}{q['tp2_line_err']:>+10.1f}{q['tp2_bound']:>8.1f}"
              f"{r50.get('tp_swell_err', float('nan')):>+10.1f}")
    A = [r for r in rows if r["scheme"] == "area"]
    for k, lab in (("tp_wind_err", "风浪峰 Tp1"), ("tp_swell_err", "涌浪峰 Tp2")):
        v = np.array([r[k] for r in A if np.isfinite(r.get(k, np.nan))])
        b = np.median([q[f"{'tp1' if 'Tp1' in lab else 'tp2'}_bound"]
                       for q in qb.values() if q])
        print(f"  {lab}：中位{np.median(v):+.2f}%  范围[{v.min():+.2f}%, {v.max():+.2f}%]  "
              f"|误差|≤5% 占 {100*np.mean(np.abs(v) <= 5):.0f}%  "
              f"|误差|≤上限({b:.1f}%) 占 {100*np.mean(np.abs(v) <= b):.0f}%")
    json.dump({str(k): v for k, v in qb.items()},
              open(f"{OUT}/tp_quantization.json", "w"), indent=1)

    # ── 运行带 vs 分析带：带边截断诊断 ──
    print()
    print("运行带 (2.5–20 s) vs 分析带 (2.0–45 s)：带边截断诊断")
    print(f"{'工况':<10s}{'Hs':>5s}{'Tp2名':>8s}{'运行带误差%':>20s}{'分析带误差%':>20s}  结论")
    for cid in sorted(CONDS):
        g = [r for r in rows if r["cid"] == cid and r["scheme"] == "area"]
        if not g:
            continue
        g.sort(key=lambda r: r["L"])
        _, tp2n = nominal_tp(g[0]["hs"])
        o = np.array([r.get("tp_swell_ops_err", float("nan")) for r in g])
        b = np.array([r.get("tp_swell_err", float("nan")) for r in g])
        o = o[np.isfinite(o)]
        b = b[np.isfinite(b)]
        clipped = any(r.get("tp_swell_ops_clip") for r in g)
        note = "★运行带截断：随 L 变化 −2% → −16%" if clipped else ""
        print(f"{g[0]['name']:<10s}{g[0]['hs']:>5.1f}{tp2n:>8.2f}"
              f"{('%+.1f ~ %+.1f' % (o.min(), o.max())):>20s}"
              f"{('%+.1f ~ %+.1f' % (b.min(), b.max())):>20s}  {note}")
    print("  运行带上限 20 s 只能容纳 Tp2 = 10.2√Hs ≤ 20 即 Hs ≤ 3.85 m 的涌浪峰；")
    print("  Hs=4.0（Tp2=20.4 s）时涌浪峰落在带外，实测退化为带内首格（≈17.2 s，−16%）。")
    for k, lab in (("tp_wind_ops_err", "风浪峰 Tp1（运行带）"),
                   ("tp_swell_ops_err", "涌浪峰 Tp2（运行带）")):
        v = np.array([abs(r[k]) for r in rows
                      if r["scheme"] == "area" and np.isfinite(r.get(k, np.nan))])
        if v.size:
            print(f"  {lab}：|误差| 中位 {np.median(v):.1f}%  p90 {np.percentile(v, 90):.1f}%  "
                  f"≤5% 占 {100*np.mean(v <= 5):.0f}%")

    # ── 波高估计量：SIG / ZC 明细 ──
    print()
    print("=" * 96)
    print("SIG（Hs=2·A_sig）与 ZC 上跨零点 H1/3 精度（area 35 格）")
    print("=" * 96)
    for k, lab in (("hm0_err", "集合谱 Hm0"), ("ts_err", "时域 4σ"),
                   ("zc13_err", "ZC H1/3"), ("ss_err", "空间 4σ"),
                   ("sig_err", "SIG 2·A_sig")):
        v = np.array([r[k] for r in A if np.isfinite(r.get(k, np.nan))])
        sl, r2, t, n = fe_regression(rows, k, scheme="area")
        print(f"  {lab:<14s} 中位{np.median(v):+7.2f}%  范围[{v.min():+7.2f}%, {v.max():+7.2f}%]"
              f"  |中位误差|均值{np.mean(np.abs(v)):6.2f}%  FE斜率{sl:+7.2f}% (t={t:+4.1f})"
              f"  {'域敏感' if abs(t) > 2 else '域不敏感'}")
    q = np.array([r["sig_med"] / r["ss_med"] for r in A
                  if np.isfinite(r.get("ss_med", np.nan)) and r["ss_med"] > 0])
    if q.size:
        print(f"  SIG / 空间4σ = {np.median(q):.4f} ± {q.std():.4f}  ⇒ "
              f"口径常数 {100*(np.median(q)-1):+.1f}%（与海况/域尺寸无关）")
        print(f"  即 A_sig/σ = {np.median(q)*2:.3f}（半正态理论 1.090）")

    # ── 控制台汇总 ──
    print()
    print("=" * 78)
    print("逐格汇总（area 方案；误差取中位数之相对偏差）")
    print("=" * 78)
    print(f"{'工况':<10s}{'L':>4s}{'L/λp1':>8s}{'n_pts':>7s}{'密度':>7s}"
          f"{'Hm0%':>8s}{'4σts%':>8s}{'dir°':>7s}{'探针':>6s}{'std':>7s}")
    for cid in sorted(CONDS):
        for sch in ("area", "fix"):
            for L in L_ALL:
                g = [r for r in rows if r["cid"] == cid and r["scheme"] == sch and r["L"] == L]
                if not g:
                    continue
                r = g[0]
                print(f"{r['name']:<10s}{L:>4d}{r['L_over_lam']:>8.3f}{r['n_points']:>7d}"
                      f"{r['density']:>7.2f}{r['hm0_err']:>8.1f}{r['ts_err']:>8.1f}"
                      f"{r['dir_err']:>7.1f}{r['probes_used']:>6.0f}{r['hm0_std']:>7.3f}")
    print()
    print(f"输出目录: {OUT}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
