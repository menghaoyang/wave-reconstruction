#!/usr/bin/env python3
"""R2.8 / R2.9(+R2.10) 周期与浪向精度分析 + 出图。

新增指标（每格、分析窗 [330,620] s 中位）：
  周期：
    Tm_zc   上跨零点平均周期      probe_grid.csv col3
    Tp_spec 集合谱谱峰周期        probe_grid.csv col2
    Tm01/Tm02/T_pk 集合谱谱矩与峰 probe_grid_spectrum.csv 离线重算（参考真值口径）
    Tp_wind/Tp_swell 双峰分离周期 params_tp_dual.csv
  浪向：
    probe_dir 探针阵列浪向        probe_dir.csv dir_deg（±180 口径）
    grad_dir  时间窗梯度浪向      grad_dir.csv dir_deg_0_180（0~180 口径，含 180° 歧义）
参考真值：
    名义 Tp1=10.2 s、Tp2=20.4 s（Ochi τ=2.0, Tp1=5.1√Hs, Hs=4.0）
    每格集合谱 Tm01 作为 Tm_zc 的谱参考（宽谱下 Tm_zc≈Tm01，≠解析 Tm02）
"""
import csv
import glob
import os
import sys

import numpy as np

import matplotlib
matplotlib.use("Agg")
from matplotlib import font_manager
import matplotlib.pyplot as plt

_REG = {f.name for f in font_manager.fontManager.ttflist}
for _zh in ("Noto Sans CJK SC", "Noto Sans CJK JP", "WenQuanYi Micro Hei"):
    if _zh in _REG:
        plt.rcParams["font.sans-serif"] = [_zh, "DejaVu Sans"]
        plt.rcParams["axes.unicode_minus"] = False
        break

EV = "/home/ouc/catkin_ws/wave_eval"
WIN_LO, WIN_HI = 330.0, 620.0
TP1, TP2 = 10.2, 20.4  # 名义双峰周期（Hs=4.0）

ROUNDS = {
    "R2.8": dict(prefix="r28_20261017_014126",
                 modes=("g0", "g1", "g2"), dirs=(5.0, 45.0, 90.0),
                 out="/home/ouc/catkin_ws/src/docs/report/20261017_round28_holes"),
    "R2.9": dict(prefix="r29_20261018_171924",
                 modes=("m0", "m1", "m2", "m3"), dirs=(5.0, 45.0, 90.0),
                 out="/home/ouc/catkin_ws/src/docs/report/20261018_round29_holes"),
    "R2.10": dict(prefix="r210_20261019_102711",
                  modes=("m0", "m1", "m2"), dirs=(5.0, 45.0, 90.0),
                  suffix="_c9",
                  out="/home/ouc/catkin_ws/src/docs/report/20261019_round210_holes_ext"),
}


def rel_t(t0):
    return lambda t: t - t0


def read_echo_rows(path):
    """rostopic echo -p 通用解析：返回 (t0, rows)，rows 每行 = [t_rel, *values]。"""
    if not os.path.exists(path):
        return None, []
    raw = list(csv.reader(open(path)))
    if not raw:
        return None, []
    li = next((i for i, r in enumerate(raw)
               if len(r) > 9 and r[1].startswith(("field", "%time")) is False or
               (len(r) > 9 and not r[0][0:1].isdigit() and "time" in r[0].lower())), None)
    # 数据行 = 首列是数字的行
    t0, rows = None, []
    for r in raw:
        try:
            t = float(r[0])
        except (ValueError, IndexError):
            continue
        if t > 1e11:
            t /= 1e9
        if t0 is None:
            t0 = t
        try:
            vals = [float(x) for x in r[9:]]
        except ValueError:
            continue
        rows.append((t - t0, vals))
    return t0, rows


def win_vals(rows, n=None, lo=WIN_LO, hi=WIN_HI):
    """取窗内数据；n=None 取整行 values，否则取行尾 n 列。"""
    out = []
    for rel, vals in rows:
        if not (lo <= rel < hi):
            continue
        out.append(vals if n is None else vals[-n:])
    return out


def med_cols(rows, n):
    v = win_vals(rows, n)
    if not v:
        return [float("nan")] * n
    a = np.array(v, dtype=float)
    a[~np.isfinite(a)] = np.nan
    return [float(np.nanmedian(a[:, i])) for i in range(a.shape[1])]


def spectrum_metrics(path, lo=WIN_LO, hi=WIN_HI):
    """逐行可变 nf 解析集合谱 → (T_pk, Tm01, Tm02, Hs_spec, S_med)。"""
    if not os.path.exists(path):
        return (float("nan"),) * 4, None, None
    raw = list(csv.reader(open(path)))
    li = next((i for i, r in enumerate(raw)
               if any("freq_hz_then_S" in c for c in r)), None)
    if li is None:
        return (float("nan"),) * 4, None, None
    t0, S_list, f_ref = None, [], None
    for r in raw[li:]:
        try:
            t = float(r[0])
            nf = int(r[3])
        except (ValueError, IndexError):
            continue
        if t > 1e11:
            t /= 1e9
        if t0 is None:
            t0 = t
        rel = t - t0
        if not (lo <= rel < hi):
            continue
        try:
            vals = [float(x) for x in r[9:9 + 2 * nf]]
        except (ValueError, IndexError):
            continue
        if len(vals) < 2 * nf:
            continue
        f_ref = np.array(vals[:nf])
        S_list.append(np.array(vals[nf:2 * nf]))
    if not S_list or f_ref is None:
        return (float("nan"),) * 4, None, None
    df = float(np.median(np.diff(f_ref)))
    fcom = np.arange(df, 1.0 + df / 2, df)  # 固定公共频率轴（0~1 Hz）
    Smat = []
    for SS in S_list:
        if len(SS) != len(f_ref):
            continue
        Smat.append(np.interp(fcom, f_ref, SS, left=0.0, right=0.0))
    if not Smat:
        return (float("nan"),) * 4, None, None
    Smat = np.array(Smat)
    S = np.nanmedian(Smat, axis=0)
    m0 = np.trapz(S, fcom)
    m1 = np.trapz(fcom * S, fcom)
    m2 = np.trapz(fcom ** 2 * S, fcom)
    t_pk = 1.0 / fcom[int(np.argmax(S))] if np.argmax(S) > 0 else float("nan")
    tm01 = m0 / m1 if m1 > 0 else float("nan")
    tm02 = np.sqrt(m0 / m2) if m2 > 0 else float("nan")
    return (t_pk, tm01, tm02, 4.0 * np.sqrt(m0)), fcom, S


def cell_metrics(cell):
    """cell = 完整格前缀。返回指标 dict。"""
    m = {"cell": cell}
    # series：真值浪向
    _, srows = read_echo_rows(f"{EV}/{cell}_series.csv")
    # series.csv 列结构不同（非 echo 数组），改用 csv.DictReader 读 gen_dir_deg
    gen_dir = float("nan")
    try:
        srs = list(csv.DictReader(open(f"{EV}/{cell}_series.csv")))
        t0s = float(srs[0]["t_sec"])
        vals = [float(r["gen_dir_deg"]) for r in srs
                if 330.0 <= float(r["t_sec"]) - t0s < 620.0
                and r["gen_dir_deg"] not in ("", "nan")]
        gen_dir = float(np.nanmedian(vals)) if vals else float("nan")
    except Exception:
        pass
    m["gen_dir"] = gen_dir

    # probe_grid: [Hm0, Tp_spec, Tm_zc, n_used, n_total]
    _, pg = read_echo_rows(f"{EV}/{cell}_probe_grid.csv")
    h, tp, tm, nu, nt = med_cols(pg, 5)
    m.update(grid_hm0=h, tp_spec=tp, tm_zc=tm, pg_nu=nu, pg_nt=nt)

    # 集合谱（离线重算矩）
    (t_pk, tm01, tm02, hs_spec), _, _ = spectrum_metrics(f"{EV}/{cell}_probe_grid_spectrum.csv")
    m.update(spec_tpk=t_pk, spec_tm01=tm01, spec_tm02=tm02, spec_hs=hs_spec)

    # params_tp_dual: [Tp_wind, Tp_swell, split, valley, n_peaks, auto]
    _, td = read_echo_rows(f"{EV}/{cell}_params_tp_dual.csv")
    tw, tsw = med_cols(td, 6)[:2]
    m.update(tp_wind=tw, tp_swell=tsw)

    # probe_dir: [dir_deg, tau_x, tau_y, corr_x, corr_y, bx, by]
    _, pd_ = read_echo_rows(f"{EV}/{cell}_probe_dir.csv")
    pv = win_vals(pd_)
    dirs = [v[0] for v in pv if np.isfinite(v[0])]
    m["probe_dir_n"] = len(dirs)
    if dirs and np.isfinite(gen_dir):
        errs = [((d - gen_dir + 180.0) % 360.0) - 180.0 for d in dirs]
        m["probe_dir_med"] = float(np.median(dirs))
        m["probe_dir_err"] = float(np.median(errs))
        m["probe_dir_errabs"] = float(np.median(np.abs(errs)))
    else:
        m["probe_dir_med"] = m["probe_dir_err"] = m["probe_dir_errabs"] = float("nan")

    # grad_dir: [dir_0_180, conf, n_frames, window]
    _, gd = read_echo_rows(f"{EV}/{cell}_grad_dir.csv")
    gv = win_vals(gd, 4)
    gdirs = [v[0] for v in gv if np.isfinite(v[0]) and v[2] >= 50]  # n_frames 门槛
    m["grad_dir_n"] = len(gdirs)
    if gdirs and np.isfinite(gen_dir):
        # 0~180 口径 vs 真值（真值约定 5~90）：误差取 0-180 差与 ±180 差的较小者
        errs = []
        for d in gdirs:
            e = abs(d - gen_dir)
            e = min(e, 180.0 - e) if e <= 180 else e
            errs.append(e)
        m["grad_dir_med"] = float(np.median(gdirs))
        m["grad_dir_err"] = float(np.median(errs))
    else:
        m["grad_dir_med"] = m["grad_dir_err"] = float("nan")
    return m


def cells_for(round_id):
    cfg = ROUNDS[round_id]
    out = []
    for mode in cfg["modes"]:
        for d in cfg["dirs"]:
            cell = f"{cfg['prefix']}_{mode}_d{int(d)}" + cfg.get("suffix", "")
            if os.path.exists(f"{EV}/{cell}_series.csv"):
                out.append((mode, d, cell))
    return out


def main():
    all_rows = []
    for rid, cfg in ROUNDS.items():
        print(f"===== {rid} ({cfg['prefix']}) =====")
        for mode, d, cell in cells_for(rid):
            m = cell_metrics(cell)
            m.update(round=rid, mode=mode, dir=d)
            all_rows.append(m)
            print(f"  {mode} d{int(d):>3}: Tm_zc={m['tm_zc']:.2f} Tm01谱={m['spec_tm01']:.2f} "
                  f"Tp_spec={m['tp_spec']:.2f} Tp风/涌={m['tp_wind']:.1f}/{m['tp_swell']:.1f} "
                  f"探针浪向={m['probe_dir_med']:.1f}(err {m['probe_dir_err']:+.1f}) "
                  f"梯度浪向={m['grad_dir_med']:.1f}(err {m['grad_dir_err']:.1f}) n_pd={m['probe_dir_n']}")
    # 落盘
    import json
    outcsv = "/home/ouc/catkin_ws/wave_eval/r28_29_210_period_dir_metrics.csv"
    cols = ["round", "mode", "dir", "cell", "gen_dir",
            "tm_zc", "tp_spec", "spec_tpk", "spec_tm01", "spec_tm02", "spec_hs",
            "tp_wind", "tp_swell", "grid_hm0",
            "probe_dir_med", "probe_dir_err", "probe_dir_errabs", "probe_dir_n",
            "grad_dir_med", "grad_dir_err", "grad_dir_n"]
    with open(outcsv, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=cols, extrasaction="ignore")
        w.writeheader()
        w.writerows(all_rows)
    with open(outcsv.replace(".csv", ".json"), "w") as f:
        json.dump(all_rows, f, indent=1, ensure_ascii=False, default=float)
    print("csv:", outcsv)
    return all_rows


if __name__ == "__main__":
    rows = main()
    # 图在单独函数中生成（见 fig_period_dir.py 由本脚本追加调用）
    try:
        from fig_period_dir import make_figs
        make_figs(rows)
    except Exception as exc:  # noqa: BLE001
        print("图生成跳过:", exc)
    sys.exit(0)
