#!/usr/bin/env python3
import bisect
import csv
import itertools
import math
import subprocess
import time
from pathlib import Path


def to_floats(row):
    vals = []
    for x in row:
        try:
            vals.append(float(x))
        except Exception:
            pass
    return vals


def load_csv(path: Path):
    if (not path.exists()) or path.stat().st_size == 0:
        return []
    out = []
    with path.open("r", newline="") as f:
        rd = csv.reader(f)
        next(rd, None)
        for row in rd:
            vals = to_floats(row)
            if vals:
                out.append(vals)
    return out


def nearest(gt_t, gt_v, t):
    i = bisect.bisect_left(gt_t, t)
    if i <= 0:
        return gt_v[0]
    if i >= len(gt_t):
        return gt_v[-1]
    l = i - 1
    return gt_v[l] if abs(t - gt_t[l]) <= abs(t - gt_t[i]) else gt_v[i]


def mae(arr):
    return (sum(abs(v) for v in arr) / len(arr)) if arr else float("nan")


def safe_terminate(p):
    if p and p.poll() is None:
        try:
            p.terminate()
            p.wait(timeout=5)
        except Exception:
            try:
                p.kill()
            except Exception:
                pass


def main():
    base = Path('/home/ouc/catkin_ws/wave_eval') / f"zc_t_scan_{time.strftime('%Y%m%d_%H%M%S')}"
    base.mkdir(parents=True, exist_ok=True)

    zc_min_periods = [1.8, 2.0, 2.2]
    zc_max_periods = [16.0, 18.0, 20.0]
    zc_series_modes = ["median", "mean"]
    zc_smooth_windows = [3, 5]
    combos = list(itertools.product(zc_min_periods, zc_max_periods, zc_series_modes, zc_smooth_windows))

    capture_secs = 90
    warmup_secs = 8

    # fixed params from current robust setup
    sig_probe_mode = "grid"
    sig_window_sec = 180.0

    rows = []
    for idx, (zc_min, zc_max, zc_mode, zc_smooth) in enumerate(combos, 1):
        case = base / f"case_{idx:02d}"
        case.mkdir(exist_ok=True)
        run_log = case / "run.log"

        p_launch = p_sum = p_zc = None
        f_sum = f_zc = None

        with run_log.open("w") as log:
            launch_cmd = [
                "roslaunch", "chapter10_tutorials", "wave_reconstruction_eval.launch",
                "method:=fft",
                f"csv_output_dir:={case}",
                "csv_use_timestamp_dir:=false",
                "csv_prefix:=eval",
                f"livox_wave_processor/sig_probe_mode:={sig_probe_mode}",
                f"livox_wave_processor/sig_window_sec:={sig_window_sec}",
                f"livox_wave_processor/zc_series_mode:={zc_mode}",
                f"livox_wave_processor/zc_min_period:={zc_min}",
                f"livox_wave_processor/zc_max_period:={zc_max}",
                f"livox_wave_processor/zc_smooth_window:={zc_smooth}",
            ]
            p_launch = subprocess.Popen(launch_cmd, stdout=log, stderr=subprocess.STDOUT)
            try:
                time.sleep(warmup_secs)
                f_sum = (case / "summary_gen.csv").open("w")
                f_zc = (case / "params_zc.csv").open("w")
                p_sum = subprocess.Popen(["rostopic", "echo", "-p", "/wave/summary_gen"], stdout=f_sum, stderr=subprocess.DEVNULL)
                p_zc = subprocess.Popen(["rostopic", "echo", "-p", "/wave/params_zc"], stdout=f_zc, stderr=subprocess.DEVNULL)
                time.sleep(capture_secs)
            finally:
                safe_terminate(p_sum)
                safe_terminate(p_zc)
                safe_terminate(p_launch)
                for fp in (f_sum, f_zc):
                    try:
                        if fp:
                            fp.close()
                    except Exception:
                        pass

        summary = load_csv(case / "summary_gen.csv")
        zc = load_csv(case / "params_zc.csv")

        gt_t, gt_tp = [], []
        for vals in summary:
            if len(vals) >= 4:
                gt_t.append(vals[0])
                gt_tp.append(vals[-2])

        zc_et = []
        if gt_t:
            for vals in zc:
                if len(vals) >= 3:
                    t = vals[0]
                    tz = vals[-1]
                    zc_et.append(tz - nearest(gt_t, gt_tp, t))

        zc_t_mae = mae(zc_et)
        zc_samples = len(zc_et)

        if math.isnan(zc_t_mae):
            rank_score = 1e9
        else:
            rank_score = zc_t_mae + (0.0 if zc_samples >= 5 else (5 - zc_samples) * 0.2)

        row = {
            "case": idx,
            "zc_min_period": zc_min,
            "zc_max_period": zc_max,
            "zc_series_mode": zc_mode,
            "zc_smooth_window": zc_smooth,
            "zc_samples": zc_samples,
            "zc_t_mae_s": zc_t_mae,
            "rank_score": rank_score,
            "target_met": int((not math.isnan(zc_t_mae)) and zc_t_mae < 1.5),
            "case_dir": str(case),
        }
        rows.append(row)

        print(
            f"[{idx}/{len(combos)}] zc_t_mae={zc_t_mae:.4f} samples={zc_samples} "
            f"mode={zc_mode} min={zc_min} max={zc_max} smooth={zc_smooth}"
        )

    rows_sorted = sorted(rows, key=lambda r: r["rank_score"])

    out_csv = base / "scan_results_zc_t.csv"
    with out_csv.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows_sorted[0].keys()))
        w.writeheader()
        w.writerows(rows_sorted)

    best = rows_sorted[0]
    met = [r for r in rows_sorted if r["target_met"] == 1]

    out_txt = base / "best_params_zc_t.txt"
    with out_txt.open("w") as f:
        f.write("Best by rank_score\n")
        for k, v in best.items():
            f.write(f"{k}: {v}\n")
        f.write("\nBest meeting zc_t_mae < 1.5s\n")
        if not met:
            f.write("NONE\n")
        else:
            for k, v in met[0].items():
                f.write(f"{k}: {v}\n")

    print("OUT_DIR", base)
    print("RESULT_CSV", out_csv)
    print("BEST_TXT", out_txt)
    print("TARGET_COUNT", len(met))


if __name__ == "__main__":
    main()
