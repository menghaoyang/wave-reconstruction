#!/usr/bin/env python3
import argparse
import csv
import math
import os
from collections import defaultdict

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

METHOD_ORDER = ["fft", "grid", "mls", "neural", "neural_cuda", "poisson", "spec_ls"]
METHOD_LABELS = {
    "fft": "FFT",
    "grid": "Grid",
    "mls": "MLS",
    "neural": "Neural",
    "neural_cuda": "Neural-CUDA",
    "poisson": "Poisson",
    "spec_ls": "Spec-LS",
}
METHOD_COLORS = {
    "fft": "#1f77b4",
    "grid": "#ff7f0e",
    "mls": "#2ca02c",
    "neural": "#d62728",
    "neural_cuda": "#17becf",
    "poisson": "#9467bd",
    "spec_ls": "#8c564b",
}


def to_float(value, default=float("nan")):
    try:
        return float(value)
    except Exception:
        return default


def load_summary(summary_csv):
    rows = []
    with open(summary_csv, newline="") as handle:
        reader = csv.DictReader(handle)
        for row in reader:
            if not row:
                continue
            rows.append(row)
    return rows


def downsample(xs, ys, max_points):
    if len(xs) <= max_points:
        return xs, ys
    step = max(1, len(xs) // max_points)
    idxs = list(range(0, len(xs), step))
    if idxs[-1] != len(xs) - 1:
        idxs.append(len(xs) - 1)
    return [xs[i] for i in idxs], [ys[i] for i in idxs]


def load_series(csv_path, kind, max_points):
    if not csv_path or not os.path.isfile(csv_path):
        return [], []

    xs = []
    ys = []
    t0_ns = None
    with open(csv_path, newline="") as handle:
        reader = csv.reader(handle)
        next(reader, None)
        for row in reader:
            if not row:
                continue
            t_ns = to_float(row[0])
            if not math.isfinite(t_ns):
                continue
            if kind == "error":
                value = to_float(row[-4])
            else:
                value = to_float(row[-5])
            if not math.isfinite(value):
                continue
            if t0_ns is None:
                t0_ns = t_ns
            xs.append((t_ns - t0_ns) / 1e9 / 60.0)
            ys.append(value)
    return downsample(xs, ys, max_points)


def annotate_bars(ax, bars, values, fmt):
    for bar, value in zip(bars, values):
        if not math.isfinite(value):
            continue
        ax.text(
            bar.get_x() + bar.get_width() * 0.5,
            bar.get_height(),
            fmt.format(value),
            ha="center",
            va="bottom",
            fontsize=8,
            rotation=90,
        )


def plot_case_panels(axes, case_rows, case_title, max_points, set_titles=True, case_tag=None):
    ax_acc, ax_speed, ax_acc_bar, ax_speed_bar = axes
    rows_by_method = {row["method"]: row for row in case_rows}

    acc_bar_labels = []
    acc_bar_values = []
    acc_bar_colors = []
    speed_bar_labels = []
    speed_bar_values = []
    speed_bar_colors = []

    for method in METHOD_ORDER:
        row = rows_by_method.get(method)
        if row is None:
            continue
        label = METHOD_LABELS.get(method, method)
        color = METHOD_COLORS.get(method, "#333333")

        err_x, err_y = load_series(row.get("err_csv", ""), "error", max_points)
        speed_x, speed_y = load_series(row.get("timing_csv", ""), "speed", max_points)

        if err_x and err_y:
            ax_acc.plot(err_x, err_y, color=color, linewidth=1.5, label=label)
        if speed_x and speed_y:
            ax_speed.plot(speed_x, speed_y, color=color, linewidth=1.5, label=label)

        rmse_mean = to_float(row.get("rmse_mean", "nan"))
        fps_mean = to_float(row.get("total_fps_mean", "nan"))
        if math.isfinite(rmse_mean):
            acc_bar_labels.append(label)
            acc_bar_values.append(rmse_mean)
            acc_bar_colors.append(color)
        if math.isfinite(fps_mean):
            speed_bar_labels.append(label)
            speed_bar_values.append(fps_mean)
            speed_bar_colors.append(color)

    title_prefix = case_title if case_title else "Sea State"
    if set_titles:
        ax_acc.set_title(f"{title_prefix} Real-time Accuracy")
        ax_speed.set_title(f"{title_prefix} Real-time Speed")
        ax_acc_bar.set_title(f"{title_prefix} Total Accuracy")
        ax_speed_bar.set_title(f"{title_prefix} Total Speed")
    elif case_tag:
        ax_acc.text(
            0.01,
            0.95,
            case_tag,
            transform=ax_acc.transAxes,
            ha="left",
            va="top",
            fontsize=11,
            fontweight="bold",
            bbox={"facecolor": "white", "alpha": 0.8, "edgecolor": "none"},
        )

    if ax_acc.lines:
        ax_acc.legend(loc="upper right", fontsize=8, ncol=2)
    else:
        ax_acc.text(0.5, 0.5, "no accuracy data", transform=ax_acc.transAxes, ha="center", va="center")
    ax_acc.set_xlabel("Elapsed Time (min)")
    ax_acc.set_ylabel("RMSE (m)")
    ax_acc.grid(True, alpha=0.3)

    if ax_speed.lines:
        ax_speed.legend(loc="upper right", fontsize=8, ncol=2)
    else:
        ax_speed.text(0.5, 0.5, "no speed data", transform=ax_speed.transAxes, ha="center", va="center")
    ax_speed.set_xlabel("Elapsed Time (min)")
    ax_speed.set_ylabel("FPS")
    ax_speed.grid(True, alpha=0.3)

    if acc_bar_labels:
        bars = ax_acc_bar.bar(acc_bar_labels, acc_bar_values, color=acc_bar_colors, alpha=0.9)
        annotate_bars(ax_acc_bar, bars, acc_bar_values, "{:.4f}")
        ax_acc_bar.tick_params(axis="x", rotation=20)
    else:
        ax_acc_bar.text(0.5, 0.5, "no summary accuracy data", transform=ax_acc_bar.transAxes, ha="center", va="center")
    ax_acc_bar.set_ylabel("Mean RMSE (m)")
    ax_acc_bar.grid(True, axis="y", alpha=0.3)

    if speed_bar_labels:
        bars = ax_speed_bar.bar(speed_bar_labels, speed_bar_values, color=speed_bar_colors, alpha=0.9)
        annotate_bars(ax_speed_bar, bars, speed_bar_values, "{:.2f}")
        ax_speed_bar.tick_params(axis="x", rotation=20)
    else:
        ax_speed_bar.text(0.5, 0.5, "no summary speed data", transform=ax_speed_bar.transAxes, ha="center", va="center")
    ax_speed_bar.set_ylabel("Mean FPS")
    ax_speed_bar.grid(True, axis="y", alpha=0.3)



def save_case_figure(case_id, case_title, case_rows, output_dir, max_points):
    fig, axes = plt.subplots(2, 2, figsize=(16, 10), dpi=150)
    plot_case_panels(axes.ravel(), case_rows, case_title, max_points, set_titles=True)
    fig.tight_layout()
    output_path = os.path.join(output_dir, f"{case_id}_accuracy_speed_compare.png")
    fig.savefig(output_path)
    plt.close(fig)
    print(f"saved_case_plot={output_path}")
    return output_path



def save_overview(case_groups, output_dir, max_points):
    case_ids = [case_id for case_id in ["low", "mid", "high"] if case_id in case_groups]
    extra_ids = [case_id for case_id in case_groups.keys() if case_id not in case_ids]
    case_ids.extend(sorted(extra_ids))
    if not case_ids:
        return None

    fig, axes = plt.subplots(len(case_ids), 4, figsize=(24, 5.5 * len(case_ids)), dpi=150)
    if len(case_ids) == 1:
        axes = [axes]

    for row_idx, case_id in enumerate(case_ids):
        case_rows = case_groups[case_id]
        case_title = case_rows[0].get("case_label", case_id)
        plot_case_panels(
            axes[row_idx],
            case_rows,
            case_title,
            max_points,
            set_titles=(row_idx == 0),
            case_tag=case_title,
        )

    fig.suptitle("Fit Accuracy-Speed Comparison Overview", fontsize=16)
    fig.tight_layout(rect=[0.0, 0.0, 1.0, 0.98])
    output_path = os.path.join(output_dir, "all_cases_accuracy_speed_overview.png")
    fig.savefig(output_path)
    plt.close(fig)
    print(f"saved_overview_plot={output_path}")
    return output_path



def main():
    parser = argparse.ArgumentParser(description="Plot fit accuracy/speed comparison for reconstruction methods.")
    parser.add_argument("--summary-csv", required=True)
    parser.add_argument("--output-dir", required=True)
    parser.add_argument("--case-id", default="")
    parser.add_argument("--max-points", type=int, default=1500)
    args = parser.parse_args()

    os.makedirs(args.output_dir, exist_ok=True)
    rows = load_summary(args.summary_csv)
    if not rows:
        raise SystemExit("summary csv is empty")

    case_groups = defaultdict(list)
    for row in rows:
        case_groups[row["case_id"]].append(row)

    if args.case_id:
        if args.case_id not in case_groups:
            raise SystemExit(f"case_id not found in summary: {args.case_id}")
        case_rows = case_groups[args.case_id]
        case_title = case_rows[0].get("case_label", args.case_id)
        save_case_figure(args.case_id, case_title, case_rows, args.output_dir, args.max_points)
        return

    for case_id, case_rows in sorted(case_groups.items()):
        case_title = case_rows[0].get("case_label", case_id)
        save_case_figure(case_id, case_title, case_rows, args.output_dir, args.max_points)

    if len(case_groups) > 1:
        save_overview(case_groups, args.output_dir, args.max_points)


if __name__ == "__main__":
    main()
