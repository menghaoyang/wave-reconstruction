#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R5.11 分析器：分段稳态、切换代价、收敛时间与空帧率拐点。

设计依据：`src/docs/superpowers/specs/2026-11-06-varying-domain-aperture-design.md`（v6）§7

只做与实验结论直接相关的统计；真值由 `wave_truth` 按“当前区域”重算（调用方负责）。
本模块的纯函数无 ROS/无文件依赖，便于单测。
"""
import math
import os
import statistics
from typing import List, Optional, Sequence, Tuple

# 95% 双侧 Student-t（df -> t），无 scipy 时用手写表；df>30 用 1.96 保守近似
_T975 = {
    1: 12.706, 2: 4.303, 3: 3.182, 4: 2.776, 5: 2.571, 6: 2.447, 7: 2.365,
    8: 2.306, 9: 2.262, 10: 2.228, 11: 2.201, 12: 2.179, 13: 2.160,
    14: 2.145, 15: 2.131, 16: 2.120, 17: 2.110, 18: 2.101, 19: 2.093,
    20: 2.086, 21: 2.080, 22: 2.074, 23: 2.069, 24: 2.064, 25: 2.060,
    26: 2.056, 27: 2.052, 28: 2.048, 29: 2.045, 30: 2.042,
}


def _t975(df: int) -> float:
    if df <= 0:
        return float("nan")
    return _T975.get(int(df), 1.96)


def segment_bounds(t0: float, duration: float, n: int) -> List[Tuple[float, float]]:
    """把 ``[t0, ∞)`` 按 ``duration`` 切成 ``n`` 段（半开区间，floor 语义）。"""
    if n <= 0:
        return []
    dur = float(duration)
    if (not math.isfinite(dur)) or dur <= 0.0:
        return [(float(t0), float("inf"))]
    out: List[Tuple[float, float]] = []
    for k in range(int(n)):
        a = float(t0) + k * dur
        out.append((a, a + dur))
    return out


def steady_stats(errs: Sequence[float]) -> Tuple[float, float, float, int]:
    """返回 ``(mean, ci_low, ci_high, n)``；n=1 时 CI 退化为点估计。"""
    vals = [float(v) for v in errs if v is not None and math.isfinite(float(v))]
    n = len(vals)
    if n == 0:
        nan = float("nan")
        return nan, nan, nan, 0
    mean = float(statistics.median(vals)) if n > 2 else float(statistics.fmean(vals))
    if n == 1:
        return mean, mean, mean, 1
    sd = float(statistics.stdev(vals))
    se = sd / math.sqrt(n)
    half = _t975(n - 1) * se
    return mean, mean - half, mean + half, n


def first_settle(ts: Sequence[float], errs: Sequence[float], tol: float,
                 hold_sec: float = 60.0) -> Optional[float]:
    """首次并持续 ``hold_sec`` 落在 ``±tol`` 内的时间；未达成返回 ``None``。"""
    if len(ts) != len(errs) or not ts:
        return None
    for i, (t, e) in enumerate(zip(ts, errs)):
        if not (math.isfinite(float(e)) and abs(float(e)) <= float(tol)):
            continue
        # 检查其后 hold_sec 内是否全部达标
        ok = True
        for j in range(i, len(ts)):
            if float(ts[j]) - float(t) > float(hold_sec):
                break
            if not (math.isfinite(float(errs[j])) and abs(float(errs[j])) <= float(tol)):
                ok = False
                break
        if ok:
            return float(t)
    return None


def find_knee(xs: Sequence[float], ys: Sequence[float]) -> Optional[float]:
    """“离首尾连线最远点”法求拐点。

    用于把“盒级误差 vs 空帧率”曲线折成两段直线，交点的横坐标即建议的 ``p_max``。
    """
    if len(xs) != len(ys) or len(xs) < 3:
        return None
    x0, x1 = float(xs[0]), float(xs[-1])
    y0, y1 = float(ys[0]), float(ys[-1])
    if not all(math.isfinite(v) for v in (x0, x1, y0, y1)) or x1 == x0:
        return None
    best_i, best_d = -1, -1.0
    for i in range(1, len(xs) - 1):
        x, y = float(xs[i]), float(ys[i])
        if not (math.isfinite(x) and math.isfinite(y)):
            continue
        # 点到直线 (x0,y0)-(x1,y1) 的垂直距离（用面积/底长）
        num = abs((y1 - y0) * x - (x1 - x0) * y + x1 * y0 - y1 * x0)
        den = math.hypot(y1 - y0, x1 - x0)
        d = num / den if den > 0 else 0.0
        if d > best_d:
            best_i, best_d = i, d
    return float(xs[best_i]) if best_i > 0 else None


def median_ci_diff(a: Sequence[float], b: Sequence[float], reps: int = 400,
                    seed: int = 0) -> Tuple[float, float, float, int]:
    """两组样本的**中位数差**与 95% CI（自助法，固定种子可复现）。

    与稳态表保持同一统计量（中位数），避免"表里是 0.5x、Δ 是 1.5x"的口径错配。
    返回 ``(diff, ci_low, ci_high, n_min)``。
    """
    import random

    va = [float(v) for v in a if v is not None and math.isfinite(float(v))]
    vb = [float(v) for v in b if v is not None and math.isfinite(float(v))]
    if not va or not vb:
        nan = float("nan")
        return nan, nan, nan, 0
    diff = statistics.median(va) - statistics.median(vb)
    if len(va) < 2 or len(vb) < 2:
        return diff, diff, diff, min(len(va), len(vb))
    rng = random.Random(seed)
    boots: List[float] = []
    na, nb = len(va), len(vb)
    for _ in range(max(50, int(reps))):
        sa = [va[rng.randrange(na)] for _ in range(na)]
        sb = [vb[rng.randrange(nb)] for _ in range(nb)]
        boots.append(statistics.median(sa) - statistics.median(sb))
    boots.sort()
    lo = boots[int(0.025 * (len(boots) - 1))]
    hi = boots[int(0.975 * (len(boots) - 1))]
    return diff, lo, hi, min(na, nb)


def bin_stats(xs: Sequence[float], ys: Sequence[float], edges: Sequence[float]
              ) -> List[Tuple[float, float, int]]:
    """按 ``xs`` 的区间分箱后取 ``ys`` 的中位数。

    返回 ``[(box_center, median_y, n), ...]``；空箱的 ``median_y`` 为 ``nan``。
    区间为半开 ``[edges[k], edges[k+1])``，最后一箱右端闭合。
    """
    if len(xs) != len(ys):
        return []
    if len(edges) < 2:
        return []
    buckets: List[List[float]] = [[] for _ in range(len(edges) - 1)]
    last = len(edges) - 2
    for x, y in zip(xs, ys):
        fx, fy = float(x), float(y)
        if not (math.isfinite(fx) and math.isfinite(fy)):
            continue
        for k in range(len(edges) - 1):
            lo, hi = float(edges[k]), float(edges[k + 1])
            if lo <= fx < hi or (k == last and fx == hi):
                buckets[k].append(fy)
                break
    out: List[Tuple[float, float, int]] = []
    for k, vals in enumerate(buckets):
        center = 0.5 * (float(edges[k]) + float(edges[k + 1]))
        if vals:
            out.append((center, float(statistics.median(vals)), len(vals)))
        else:
            out.append((center, float("nan"), 0))
    return out


# ── CSV 读取（rostopic echo -p 与具名表头两种风格） ──────────────────────
def _read_csv(path: str) -> Tuple[List[str], List[List[float]]]:
    """读 CSV，返回 ``(列名, 数值行)``；非数值列填 ``nan``。"""
    import csv
    with open(path, newline="") as fh:
        rows = list(csv.reader(fh))
    if not rows:
        return [], []
    header = rows[0]
    body: List[List[float]] = []
    for raw in rows[1:]:
        vals: List[float] = []
        for cell in raw:
            try:
                vals.append(float(cell))
            except ValueError:
                vals.append(float("nan"))
        if vals:
            body.append(vals)
    return header, body


def read_components(path: str) -> List[Tuple[float, float, float, float, float]]:
    """读生成端分量表 ``(amp, wavelength, period, dir, phase0)`` × N。"""
    if not os.path.exists(path):
        return []
    header, body = _read_csv(path)
    if not body:
        return []
    values = [v for name, v in zip(header, body[0])
              if name.startswith("field.data") and math.isfinite(v)]
    if not values or len(values) % 5:
        return []
    return [tuple(values[i:i + 5]) for i in range(0, len(values), 5)]


def _column(header: Sequence[str], body: Sequence[Sequence[float]],
            name: str) -> List[float]:
    """按列名取值；兼容 ``field.data<k>`` 形态（此时用 ``data<k>`` 名）。"""
    lowered = [h.strip() for h in header]
    key = name
    if key not in lowered:
        return []
    idx = lowered.index(key)
    return [float(r[idx]) if idx < len(r) else float("nan") for r in body]


def _echo_columns(header: Sequence[str], body: Sequence[Sequence[float]]) -> List[List[float]]:
    """把 echo 风格表转成按 ``data`` 列拆分的列表（第 0 列为时间）。"""
    t = [float(r[0]) for r in body]
    cols = [_column(header, body, f"field.data{k}") for k in range(16)]
    return [t] + [c for c in cols if c]


# ── 真值 ────────────────────────────────────────────────────────────────
def truth_pair(components, length_m: float, grid_n: Optional[int] = None,
               end_time: float = 1.0e4, duration: float = 600.0,
               dt: float = 0.05) -> Tuple[Optional[float], Optional[float]]:
    """区域 ``[-L/2, L/2]²`` 上的 ``(H1/3 面积中位, 4σ 面积平均)`` 真值。"""
    from wave_truth import dense_area_h13, dense_area_sigma4
    n = int(grid_n) if grid_n else max(3, int(round(length_m)) + 1)
    half = 0.5 * float(length_m)
    kw = dict(end_time=end_time, duration=duration, dt=dt,
              x_min=-half, x_max=half, y_min=-half, y_max=half, grid_n=n)
    return dense_area_h13(components, **kw), dense_area_sigma4(components, **kw)


def _parse_lengths(text: str) -> List[float]:
    return [float(v) for v in str(text).replace(",", " ").split() if v]


CALIBERS = (
    ("4sigma", "hs_4sigma_ts_m", "sigma4"),
    ("sig", "hs_tdsig_m", "sigma4"),
    ("zc", "zc_h13_m", "h13"),
)


def probe_grid_hm0(path: str, lo: float, hi: float) -> List[float]:
    """``probe_grid.csv`` 的集合谱 Hm0（首列时间相对首帧，单位 s）。"""
    if not path or not os.path.exists(path):
        return []
    header, body = _read_csv(path)
    hm0 = _column(header, body, "field.data0")
    if not hm0 or not body:
        return []
    t0 = float(body[0][0])
    out: List[float] = []
    for r, v in zip(body, hm0):
        if math.isfinite(v) and lo <= (float(r[0]) - t0) < hi:
            out.append(v)
    return out


def _rows_in(t: Sequence[float], a: float, b: float) -> List[int]:
    return [i for i, v in enumerate(t) if a <= v < b]


def _collect_steady(root: str, prefix: str, skip: float):
    """收集 ``{(hs, tag, seg, 口径): (L, errs)}``，供 Δ_switch 对比。"""
    out = {}
    manifest = os.path.join(root, "wave_eval", f"{prefix}_manifest.csv")
    if not os.path.exists(manifest):
        return out
    for row in _read_manifest(manifest):
        tag, lengths = row["tag"], _parse_lengths(row["domain"])
        try:
            hs = float(row.get("hs", "nan"))
        except ValueError:
            hs = float("nan")
        base = os.path.join(root, "wave_eval", f"{prefix}_{tag}")
        comps = read_components(base + "_gen_components.csv")
        if not comps or not lengths:
            continue
        header, body = _read_csv(base + "_series.csv")
        t = _column(header, body, "t_sec")
        if not t:
            continue
        duration = float(row["duration"])
        bounds = (segment_bounds(0.0, duration, len(lengths)) if duration > 0
                  else [(0.0, float("inf"))])
        for seg, (a, b) in enumerate(bounds):
            L = lengths[min(seg, len(lengths) - 1)]
            h13_true, sig4_true = truth_pair(comps, L)
            idx = _rows_in(t, float(a) + skip, float(b))
            if not idx:
                continue
            for label, col, ref in CALIBERS:
                series = _column(header, body, col)
                ref_val = sig4_true if ref == "sigma4" else h13_true
                if not series or not ref_val:
                    continue
                errs = [series[i] / ref_val - 1.0 for i in idx
                        if math.isfinite(series[i])]
                if errs:
                    out[(hs, tag, seg, label)] = (L, errs)
    return out


def delta_report(root: str, cell_prefix: str, cont_prefix: str, skip: float,
                 out=print) -> int:
    """Δ_switch = 连续臂分段稳态 − 同视场单格稳态（消除估计器固有偏差）。"""
    cells = _collect_steady(root, cell_prefix, skip)
    cont = _collect_steady(root, cont_prefix, skip)
    if not cells or not cont:
        out(f"数据不足: cells={len(cells)} cont={len(cont)}")
        return 1
    cell_by = {}
    for (hs, _tag, _seg, label), (L, errs) in cells.items():
        key = (round(float(hs), 1), round(float(L), 1), label)
        cell_by.setdefault(key, []).extend(errs)
    out(f"{'segment':22s} {'L':>5s} {'口径':>8s} {'Δ%':>8s} {'CI低':>8s} "
        f"{'CI高':>8s} {'n':>5s}")
    for (hs, tag, seg, label), (L, errs) in sorted(
            cont.items(), key=lambda kv: (kv[0][0], kv[0][1], kv[0][2], kv[0][3])):
        key = (round(float(hs), 1), round(float(L), 1), label)
        ref = cell_by.get(key)
        if not ref:
            out(f"{tag + '/' + str(seg):22s} {L:5.1f} {label:>8s}   (缺同海况同视场单格)")
            continue
        diff, cl, ch, n = median_ci_diff(errs, ref)
        out(f"{tag + '/' + str(seg):22s} {L:5.1f} {label:>8s} "
            f"{100 * diff:8.2f} {100 * cl:8.2f} {100 * ch:8.2f} {n:5d}")
    return 0


def main(argv: Optional[Sequence[str]] = None) -> int:
    import argparse
    import glob
    import os

    ap = argparse.ArgumentParser(description="R5.11 区域变化实验分析")
    ap.add_argument("prefix", help="运行前缀，如 r511p0c")
    ap.add_argument("--skip", type=float, default=90.0, help="每段跳过的稳定时间 s")
    ap.add_argument("--bins", default="0,0.1,0.2,0.3,0.5,0.7,1.0",
                    help="空帧率分箱边界")
    ap.add_argument("--delta", default="",
                    help="分格臂前缀；给出时额外输出 Δ_switch（连续臂 − 同视场单格）")
    args = ap.parse_args(argv)

    here = os.path.dirname(os.path.abspath(__file__))
    root = os.path.join(here, "..")
    if args.delta:
        return delta_report(root, args.delta, args.prefix, args.skip)
    manifest = os.path.join(root, "wave_eval", f"{args.prefix}_manifest.csv")
    if not os.path.exists(manifest):
        print(f"缺少清单: {manifest}")
        return 2
    edges = _parse_lengths(args.bins)

    print(f"{'cell':22s} {'seg':>3s} {'L':>5s} {'口径':>8s} {'误差%':>8s} "
          f"{'CI低':>8s} {'CI高':>8s} {'n':>5s}")
    knee_pts: List[Tuple[float, float]] = []
    for row in _read_manifest(manifest):
        tag, lengths = row["tag"], _parse_lengths(row["domain"])
        base = os.path.join(root, "wave_eval", f'{args.prefix}_{tag}')
        comps = read_components(base + "_gen_components.csv")
        if not comps or not lengths:
            print(f"{tag:22s}  (缺分量或区域)")
            continue
        header, body = _read_csv(base + "_series.csv")
        t = _column(header, body, "t_sec")
        if not t:
            continue
        duration = float(row["duration"])
        bounds = (segment_bounds(0.0, duration, len(lengths)) if duration > 0
                  else [(0.0, float("inf"))])
        for seg, (a, b) in enumerate(bounds):
            L = lengths[min(seg, len(lengths) - 1)]
            h13_true, sig4_true = truth_pair(comps, L)
            lo, hi = float(a) + args.skip, float(b)
            idx = _rows_in(t, lo, hi)
            if not idx:
                continue
            for label, col, ref in CALIBERS:
                series = _column(header, body, col)
                ref_val = sig4_true if ref == "sigma4" else h13_true
                if not series or not ref_val:
                    continue
                errs = [series[i] / ref_val - 1.0 for i in idx
                        if math.isfinite(series[i])]
                mean, cl, ch, n = steady_stats(errs)
                if n:
                    print(f"{tag:22s} {seg:3d} {L:5.1f} {label:>8s} "
                          f"{100 * mean:8.2f} {100 * cl:8.2f} {100 * ch:8.2f} {n:5d}")
            hm0 = probe_grid_hm0(base + "_probe_grid.csv", lo, hi)
            if hm0 and sig4_true:
                mean, cl, ch, n = steady_stats([v / sig4_true - 1.0 for v in hm0])
                if n:
                    print(f"{tag:22s} {seg:3d} {L:5.1f} {'ens':>8s} "
                          f"{100 * mean:8.2f} {100 * cl:8.2f} {100 * ch:8.2f} {n:5d}")
            knee_pts.extend(_box_knee_points(base + "_box_diag.csv", sig4_true, lo, hi,
                                             t_offset=args.skip))

    if knee_pts:
        xs = [p[0] for p in knee_pts]
        ys = [p[1] for p in knee_pts]
        binned = bin_stats(xs, ys, edges)
        print("\n盒级 |相对偏差| vs 空帧率:")
        for center, med, n in binned:
            print(f"  er~{center:.2f}  med|dev|={med:.4f}  n={n}")
        used = [(c, m) for c, m, n in binned if n and math.isfinite(m)]
        if len(used) >= 3:
            p_star = find_knee([c for c, _ in used], [m for _, m in used])
            print(f"\n拐点建议 p_max ≈ {p_star}")
    return 0


def _read_manifest(path: str):
    import csv
    with open(path, newline="") as fh:
        for row in csv.DictReader(fh):
            yield row


def _box_knee_points(path: str, hs_true: Optional[float], lo: float,
                     hi: float, t_offset: float = 90.0) -> List[Tuple[float, float]]:
    """逐帧取盒级 ``|h13/当帧基线 - 1|`` 与空帧率配对（基线=低空帧率盒的中位）。

    ``box_diag`` 的首列是 **纳秒**且从录制开始（≈预热结束）起算，因此需
    先转秒再加 ``t_offset``（预热秒数）才能与 `series.csv` 的 ``t_sec`` 对齐。
    """
    if not hs_true or not path or not os.path.exists(path):
        return []
    header, body = _read_csv(path)
    if not body:
        return []
    t0 = body[0][0]
    out: List[Tuple[float, float]] = []
    for r in body:
        t_sim = (r[0] - t0) * 1e-9 + float(t_offset)
        if not (lo <= t_sim < hi):
            continue
        # 盒数按**该行**列数推算：连续臂的盒数会随区域从 1 增到 25，
        # 用首行列数会把后段的多盒行截断。
        n_box = max(0, (len(r) - 2) // 5)
        recs = []
        for k in range(n_box):
            base = 2 + 5 * k
            if base + 4 >= len(r):
                break
            er, h13 = r[base + 3], r[base + 4]
            if math.isfinite(er) and math.isfinite(h13) and h13 > 0:
                recs.append((er, h13))
        good = [h for er, h in recs if er <= 0.2]
        if len(good) < 2:
            continue
        ref = float(statistics.median(good))
        if ref <= 0:
            continue
        for er, h13 in recs:
            out.append((er, abs(h13 / ref - 1.0)))
    return out


if __name__ == "__main__":
    import sys
    sys.exit(main())
