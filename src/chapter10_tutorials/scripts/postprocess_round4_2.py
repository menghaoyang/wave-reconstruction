#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R4.2 后处理：L4 层计数 delta 表 + 双口径精度 summary + 噪点剂量曲线。

输入（--out 目录下；prefix 为编排脚本的 PREFIX_BASE，如 r52_20261029_120000）：
- <prefix>_manifest.csv              编排清单（run_round4_2_noise.sh 产出，13 列）
- <prefix>_<cell>_lse_spectrum.csv   末行 dc 10 值 [dir_deg,sigma_deg,hm0_m,tp_s,tm01_s,
                                     rss_norm,n_samples,span_sec,tp_wind_a,tp_swell_a]
- <prefix>_<cell>_probe_grid.csv     末行 dc 5 值 [Hm0_m,Tp_spec_s,Tm_zc_s,n_used,n_total]
- /tmp/<prefix>*_launch.log          eval 侧 [LAYER] 层计数日志（rospy 渲染 [INFO] [墙钟]: [LAYER] ...：
                                     头 token 纯数字/点→归一 "proc"、带节点名则保留；长 payload 可跨物理行；
                                     part=L4_mad:n=12 avg=36.00 hist={...} nan=0，见 wave_layer_counters.py）

输出（--out 目录下）：
- <prefix>_layers_delta.csv    噪点格 vs 干净格逐 (节点,层) delta 与 survival_ratio=delta/K（K=0 留空）
- <prefix>_denoise_summary.csv 每格双口径精度 + 真值参考列 hs_realized=名义×自举因子
                               （clean F0 格实测/名义；无数据回退 1−0.148）
- <prefix>_noise_curves.png    剂量曲线（x=K，y=lse Hm0 相对 hs_realized 误差%，
                               按 过滤tag/噪点模式 分线；--no-plot 或 matplotlib 不可用时跳过）

仅依赖 python3 标准库（绘图可选 matplotlib）；dc() 与 r3.13 全口径统计同语义：
行内取 float 可解析值、滤 |x|>=1e17 脏值（纳秒时间戳）与 NaN、取末 n 个。
"""
import argparse
import glob
import os
import re

# delta 配对表（同 filter_tag 的噪点格 → 干净格）：uniform F1 剂量阶梯 / F2 F3 消融 / surface
PAIRS = [
    ("A3", "A2"), ("A4", "A2"), ("A5", "A2"),   # uniform F1：K=4/12/24 vs K=0
    ("A6", "A6b"), ("A7", "A7b"),               # uniform F2 / F3：K=12 vs 各自 K=0 消融基线
    ("B1", "A2"), ("B2", "A2"),                 # surface F1：K=12/24 vs A2
    ("B3", "A1"),                               # surface F0：K=24 vs A1
]

# 整文件文本块匹配（适配真实 launch 日志）：块头 `[token]: [LAYER]` 的 token 为墙钟时间戳
# （纯数字/点，无节点名）或节点名；payload 到下一行首 '['（下一条 rospy 日志）或文件尾，
# 长 payload 被拆成多个物理行（续行以 `| ` 开头、无 [INFO] 前缀）时由 re.S 下惰性 `.` 自然吸收。
LAYER_BLOCK_RE = re.compile(r"\[([^\]]+)\]:\s*\[LAYER\]\s+(.*?)(?=\n\[|\Z)", re.S)
LAYER_PART_RE = re.compile(r"(\w+):n=(\d+)\s+avg=([\d.eE+-]+)")
LSE_FIELDS = ["dir_deg", "sigma_deg", "hm0_m", "tp_s", "tm01_s",
              "rss_norm", "n_samples", "span_sec", "tp_wind_a", "tp_swell_a"]
PROBE_FIELDS = ["Hm0_m", "Tp_spec_s", "Tm_zc_s", "n_used", "n_total"]
HS_REALIZED_FACTOR = 1.0 - 0.148   # 0.852：长峰 −14.8% 实现偏差恒定口径


def dc(line_or_fields, n):
    """仓库惯例：行内取 float 可解析值、滤 |x|>=1e17 脏值（纳秒时间戳）与 NaN、取末 n 个。

    line_or_fields 可为原始 CSV 行字符串（按逗号切）或字段 list；n<=0 返回空表。
    """
    if line_or_fields is None:
        return []
    if isinstance(line_or_fields, str):
        fields = line_or_fields.rstrip("\r\n").split(",")
    else:
        fields = list(line_or_fields)
    vals = []
    for f in fields:
        try:
            x = float(f)
        except (TypeError, ValueError):
            continue
        if x != x or abs(x) >= 1e17:   # NaN 与 1e17 级时间戳脏值一并丢弃
            continue
        vals.append(x)
    if n <= 0:
        return []
    return vals[-n:]


def _last_line(path):
    """取文件最后一个非空行；文件不存在返回 None。"""
    if not path or not os.path.exists(path):
        return None
    last = None
    with open(path) as f:
        for line in f:
            if line.strip():
                last = line
    return last


def load_manifest(path):
    """manifest 13 列 → list[dict]（csv.DictReader）。"""
    import csv
    with open(path) as f:
        return list(csv.DictReader(f))


def _norm_node(tok):
    """块头 token → 节点键：纯数字/点（rospy 墙钟时间戳，真实 launch 日志无节点名）→ "proc"；
    否则视为节点名，去首部 '/' 保留（如 [/wave_reconstruction]:）。"""
    tok = tok.strip()
    return "proc" if re.fullmatch(r"[0-9.]+", tok) else tok.lstrip("/")


def parse_layers(log_path):
    """解析 [LAYER] 日志 → dict[(节点, 层名)] = 末次 avg（按文件顺序覆盖）。

    整文件文本块匹配（LAYER_BLOCK_RE）：块头 token 经 _norm_node 归一为节点键
    （真实 launch 日志为墙钟时间戳→"proc"；带节点名的日志保留节点名），
    payload 可跨物理行，层串内逐 part 用 LAYER_PART_RE 提取 (层名, n, avg)；
    不同节点同名层各记各键、绝不混并。
    """
    out = {}
    if not log_path or not os.path.exists(log_path):
        return out
    with open(log_path, encoding="utf-8", errors="replace") as f:
        text = f.read()
    for bm in LAYER_BLOCK_RE.finditer(text):
        node = _norm_node(bm.group(1))
        for layer, _n, avg in LAYER_PART_RE.findall(bm.group(2)):
            out[(node, layer)] = float(avg)
    return out


def _cell_from_log(basename, prefix):
    """日志文件名 → 格名：去 _launch.log/_gen.log 后缀与前缀；不属于本轮返回 None。"""
    for suf in ("_launch.log", "_gen.log"):
        if basename.endswith(suf):
            stem = basename[:-len(suf)]
            break
    else:
        return None
    if prefix and stem.startswith(prefix):
        stem = stem[len(prefix):]
    cell = stem.strip("_")
    return cell or None


def collect_layers(prefix, gen_log_glob, eval_log_glob):
    """按 glob 收集各格层计数：gen 先解析、eval 后解析覆盖同键；返回 dict[cell][ (node,layer) ]。"""
    layers = {}
    for pat in (gen_log_glob, eval_log_glob):
        if not pat:
            continue
        for path in sorted(glob.glob(pat)):
            cell = _cell_from_log(os.path.basename(path), prefix)
            if cell is None:
                continue
            lay = parse_layers(path)
            if not lay:
                continue
            merged = dict(layers.get(cell, {}))
            merged.update(lay)
            layers[cell] = merged
    return layers


def build_deltas(manifest, layers_by_cell):
    """噪点格 vs 干净格（配对表 PAIRS）逐 (节点,层) delta 行。

    每行：cell_clean,cell_noise,node,layer,avg_clean,avg_noise,delta,survival_ratio=delta/K
    （K 取噪点格 manifest 的 noise_k；K=0 时 ratio 留空不除）。
    """
    by_cell = {}
    for row in manifest:
        by_cell[str(row.get("cell", "")).strip()] = row
    out = []
    for noise_cell, clean_cell in PAIRS:
        r_noise = by_cell.get(noise_cell)
        r_clean = by_cell.get(clean_cell)
        if r_noise is None or r_clean is None:
            continue
        lay_noise = layers_by_cell.get(noise_cell, {})
        lay_clean = layers_by_cell.get(clean_cell, {})
        if not lay_noise or not lay_clean:
            print("[提示] delta 跳过 %s vs %s：日志层数据不全" % (noise_cell, clean_cell))
            continue
        try:
            k = float(r_noise.get("noise_k", "0"))
        except (TypeError, ValueError):
            k = 0.0
        for node_layer in sorted(set(lay_noise) & set(lay_clean)):
            avg_clean = lay_clean[node_layer]
            avg_noise = lay_noise[node_layer]
            delta = avg_noise - avg_clean
            out.append({
                "cell_clean": clean_cell,
                "cell_noise": noise_cell,
                "node": node_layer[0],
                "layer": node_layer[1],
                "avg_clean": "%.2f" % avg_clean,
                "avg_noise": "%.2f" % avg_noise,
                "delta": "%.4f" % delta,
                "survival_ratio": "" if k == 0 else "%.6f" % (delta / k),
            })
    return out


def _fmt(v):
    """整数样值输出 %.0f，其余 %.4f（避免 n_used=9 写成 9.0000）。"""
    return ("%.0f" if abs(v - round(v)) < 1e-9 else "%.4f") % v


def build_summary(manifest, out_dir, prefix):
    """每格双口径精度 summary，写 <prefix>_denoise_summary.csv，返回行 list[dict]。

    lse_spectrum 末行 dc 10 值 + probe_grid 末行 dc 5 值；
    真值参考列 hs_realized = manifest hs 名义值 × 自举因子（fix5：clean F0 格
    实测/名义，长峰实测 ≈1.02；0.852 为 sp 短峰 cos² 特有不跨线）；
    另附 lse_hm0_err_pct = (lse_hm0 − hs_realized)/hs_realized × 100 供剂量曲线与报告直读。
    """
    rows = []
    # R4.2 fix5：实现场参考自举——优先用本轮 clean F0 格实测 Hm0/名义（长峰实测
    # 实现偏差 ≈ −1.9%；0.852 是 sp 短峰 cos² 特有值，不能跨线套用）；无数据回退
    realized_factor = HS_REALIZED_FACTOR
    realized_src = "fallback:1-0.148"
    for m in manifest:
        if str(m.get("noise_k", "")) == "0" and str(m.get("filter_tag", "")) == "F0":
            _c = str(m.get("cell", "")).strip()
            try:
                _nom = float(m.get("hs", "nan"))
                _lse = dc(_last_line(os.path.join(
                    out_dir, "%s_%s_lse_spectrum.csv" % (prefix, _c))), 10)
                if _lse and _lse == _lse and _nom == _nom and _nom > 0 and _lse[2] > 0:
                    realized_factor = _lse[2] / _nom
                    realized_src = "clean F0 格 %s 自举" % _c
            except Exception:
                pass
            break
    print("[fix5] hs_realized 参考因子 %.4f（%s）" % (realized_factor, realized_src))
    for m in manifest:
        cell = str(m.get("cell", "")).strip()
        try:
            hs_nom = float(m.get("hs", "nan"))
        except (TypeError, ValueError):
            hs_nom = float("nan")
        hs_real = hs_nom * realized_factor
        lse = dc(_last_line(os.path.join(out_dir, "%s_%s_lse_spectrum.csv" % (prefix, cell))), 10)
        probe = dc(_last_line(os.path.join(out_dir, "%s_%s_probe_grid.csv" % (prefix, cell))), 5)
        row = {
            "cell": cell,
            "noise_k": str(m.get("noise_k", "")),
            "noise_mode": str(m.get("noise_mode", "")),
            "filter_tag": str(m.get("filter_tag", "")),
            "hs_nominal_m": _fmt(hs_nom) if hs_nom == hs_nom else "",
            "hs_realized_m": _fmt(hs_real) if hs_real == hs_real else "",
        }
        for names, vals in ((["lse_" + f for f in LSE_FIELDS], lse),
                            (["probe_" + f for f in PROBE_FIELDS], probe)):
            for i, name in enumerate(names):
                row[name] = _fmt(vals[i]) if i < len(vals) else ""
        row["lse_hm0_err_pct"] = ""
        if len(lse) >= 3 and hs_real == hs_real and hs_real != 0.0:
            row["lse_hm0_err_pct"] = "%.2f" % ((lse[2] - hs_real) / hs_real * 100.0)
        rows.append(row)

    header = (["cell", "noise_k", "noise_mode", "filter_tag", "hs_nominal_m", "hs_realized_m"]
              + ["lse_" + f for f in LSE_FIELDS] + ["lse_hm0_err_pct"]
              + ["probe_" + f for f in PROBE_FIELDS])
    path = os.path.join(out_dir, "%s_denoise_summary.csv" % prefix)
    with open(path, "w") as f:
        f.write(",".join(header) + "\n")
        for r in rows:
            f.write(",".join(str(r.get(h, "")) for h in header) + "\n")
    print("summary：%s（%d 格）" % (path, len(rows)))
    return rows


def plot_curves(summary_rows, out_png):
    """剂量曲线：x=K，y=lse Hm0 相对 hs_realized 误差%，按 (filter_tag, noise_mode) 分线。

    matplotlib 不可用时打印跳过不报错。
    """
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except Exception:
        print("[提示] matplotlib 不可用，跳过剂量曲线图")
        return
    groups = {}
    for r in summary_rows:
        try:
            k = float(r.get("noise_k", ""))
            y = float(r.get("lse_hm0_err_pct", ""))
        except ValueError:
            continue
        if y != y:
            continue
        key = "%s/%s" % (r.get("filter_tag", "?"), r.get("noise_mode", "?"))
        groups.setdefault(key, []).append((k, y))
    if not groups:
        print("[提示] summary 无可画数据，跳过剂量曲线图")
        return
    plt.figure(figsize=(7.0, 4.5))
    for key in sorted(groups):
        pts = sorted(groups[key])
        plt.plot([p[0] for p in pts], [p[1] for p in pts], marker="o", label=key)
    plt.axhline(0.0, color="gray", lw=0.8, ls="--")
    plt.xlabel("noise dose K (points/frame)")
    plt.ylabel("lse Hm0 error vs hs_realized (%)")
    plt.title("R4.2 noise dose-response")
    plt.legend()
    plt.grid(True, alpha=0.3)
    plt.tight_layout()
    plt.savefig(out_png, dpi=150)
    plt.close()
    print("曲线图：%s" % out_png)


def main():
    ap = argparse.ArgumentParser(description="R4.2 后处理：L4 delta 表 + 双口径精度 summary + 剂量曲线")
    ap.add_argument("--out", default="/home/ouc/catkin_ws/wave_eval", help="数据目录（wave_eval）")
    ap.add_argument("--prefix", required=True, help="前缀基名，如 r52_20261029_120000")
    ap.add_argument("--eval-log-glob", default=None,
                    help="eval 层计数日志 glob（默认 /tmp/<prefix>*_launch.log）")
    ap.add_argument("--gen-log-glob", default="", help="gen 侧日志 glob（可选，通常无 LAYER 行）")
    ap.add_argument("--no-plot", action="store_true", help="不画剂量曲线")
    args = ap.parse_args()
    if args.eval_log_glob is None:
        args.eval_log_glob = "/tmp/%s*_launch.log" % args.prefix

    manifest_path = os.path.join(args.out, "%s_manifest.csv" % args.prefix)
    if not os.path.exists(manifest_path):
        raise SystemExit("manifest 不存在：%s" % manifest_path)
    manifest = load_manifest(manifest_path)
    print("manifest：%s（%d 格）" % (manifest_path, len(manifest)))

    layers_by_cell = collect_layers(args.prefix, args.gen_log_glob, args.eval_log_glob)
    print("层计数日志覆盖格：%s" % (sorted(layers_by_cell) or "无"))

    delta_rows = build_deltas(manifest, layers_by_cell)
    delta_path = os.path.join(args.out, "%s_layers_delta.csv" % args.prefix)
    with open(delta_path, "w") as f:
        f.write("cell_clean,cell_noise,node,layer,avg_clean,avg_noise,delta,survival_ratio\n")
        for r in delta_rows:
            f.write(",".join([r["cell_clean"], r["cell_noise"], r["node"], r["layer"],
                              r["avg_clean"], r["avg_noise"], r["delta"],
                              r["survival_ratio"]]) + "\n")
    print("delta 表：%s（%d 行）" % (delta_path, len(delta_rows)))

    summary_rows = build_summary(manifest, args.out, args.prefix)

    if not args.no_plot:
        plot_curves(summary_rows, os.path.join(args.out, "%s_noise_curves.png" % args.prefix))


if __name__ == "__main__":
    main()
