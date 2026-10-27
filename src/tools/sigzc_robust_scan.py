#!/usr/bin/env python3
import bisect
import csv
import itertools
import math
import subprocess
import time
from pathlib import Path


def to_floats(row):
    out = []
    for item in row:
        try:
            out.append(float(item))
        except Exception:
            pass
    return out


def load_csv(path: Path):
    if (not path.exists()) or path.stat().st_size == 0:
        return []
    data = []
    with path.open("r", newline="") as f:
        reader = csv.reader(f)
        next(reader, None)
        for row in reader:
            vals = to_floats(row)
            if vals:
                data.append(vals)
    return data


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


def safe_terminate(proc):
    if proc is None:
        return
    if proc.poll() is None:
        try:
            proc.terminate()
            proc.wait(timeout=5)
        except Exception:
            try:
                proc.kill()
            except Exception:
                pass


def main():
    base = Path('/home/ouc/catkin_ws/wave_eval') / f"sigzc_scan_robust_{time.strftime('%Y%m%d_%H%M%S')}"
    base.mkdir(parents=True, exist_ok=True)

    probe_modes = ["grid", "voxel"]
    sig_windows = [180.0, 300.0]
    zc_modes = ["median", "mean"]
    zc_min_periods = [1.5, 2.0]
    zc_max_periods = [16.0, 20.0]
    combos = list(itertools.product(probe_modes, sig_windows, zc_modes, zc_min_periods, zc_max_periods))

    capture_secs = 45
    warmup_secs = 8

    min_sig_samples = 5
    min_zc_samples = 5

    w_zc_t = 5.0
    w_zc_h = 1.5
    w_sig_h = 1.0

    penalty_nan_each = 200.0
    penalty_sample_short = 25.0

    results = []

    for idx, (probe_mode, sig_w, zc_mode, zc_min, zc_max) in enumerate(combos, 1):
        case = base / f"case_{idx:02d}"
        case.mkdir(exist_ok=True)
        run_log = case / "run.log"

        p_launch = p_sum = p_sig = p_zc = None
        f_sum = f_sig = f_zc = None

        with run_log.open("w") as log:
            launch_cmd = [
                "roslaunch", "chapter10_tutorials", "wave_reconstruction_eval.launch",
                "method:=fft",
                f"csv_output_dir:={case}",
                "csv_use_timestamp_dir:=false",
                "csv_prefix:=eval",
                f"livox_wave_processor/sig_probe_mode:={probe_mode}",
                f"livox_wave_processor/sig_window_sec:={sig_w}",
                f"livox_wave_processor/zc_series_mode:={zc_mode}",
                f"livox_wave_processor/zc_min_period:={zc_min}",
                f"livox_wave_processor/zc_max_period:={zc_max}",
            ]
            p_launch = subprocess.Popen(launch_cmd, stdout=log, stderr=subprocess.STDOUT)
            try:
                time.sleep(warmup_secs)
                f_sum = (case / "summary_gen.csv").open("w")
                f_sig = (case / "params_sig.csv").open("w")
                f_zc = (case / "params_zc.csv").open("w")

                p_sum = subprocess.Popen(["rostopic", "echo", "-p", "/wave/summary_gen"], stdout=f_sum, stderr=subprocess.DEVNULL)
                p_sig = subprocess.Popen(["rostopic", "echo", "-p", "/wave/params_sig"], stdout=f_sig, stderr=subprocess.DEVNULL)
                p_zc = subprocess.Popen(["rostopic", "echo", "-p", "/wave/params_zc"], stdout=f_zc, stderr=subprocess.DEVNULL)

                time.sleep(capture_secs)
            finally:
                safe_terminate(p_sum)
                safe_terminate(p_sig)
                safe_terminate(p_zc)
                safe_terminate(p_launch)
                for fp in (f_sum, f_sig, f_zc):
                    try:
                        if fp:
                            fp.close()
                    except Exception:
                        pass

        summary = load_csv(case / "summary_gen.csv")
        sig = load_csv(case / "params_sig.csv")
        zc = load_csv(case / "params_zc.csv")

        gt_t, gt_h, gt_tp = [], [], []
        for vals in summary:
            if len(vals) >= 4:
                gt_t.append(vals[0])
                gt_h.append(vals[-3])
                gt_tp.append(vals[-2])

        sig_eh = []
        if gt_t:
            for vals in sig:
                if len(vals) >= 5:
                    t = vals[0]
                    hs = vals[-4]
                    sig_eh.append(hs - nearest(gt_t, gt_h, t))

        zc_eh, zc_et = [], []
        if gt_t:
            for vals in zc:
                if len(vals) >= 3:
                    t = vals[0]
                    hs = vals[-2]
                    tz = vals[-1]
                    zc_eh.append(hs - nearest(gt_t, gt_h, t))
                    zc_et.append(tz - nearest(gt_t, gt_tp, t))

        sig_h_mae = mae(sig_eh)
        zc_h_mae = mae(zc_eh)
        zc_t_mae = mae(zc_et)

        sig_samples = len(sig_eh)
        zc_samples = min(len(zc_eh), len(zc_et))

        nan_count = int(math.isnan(sig_h_mae)) + int(math.isnan(zc_h_mae)) + int(math.isnan(zc_t_mae))
        sample_penalty = (
            max(0, min_sig_samples - sig_samples) * penalty_sample_short
            + max(0, min_zc_samples - zc_samples) * penalty_sample_short
        )
        nan_penalty = nan_count * penalty_nan_each

        sig_h_safe = sig_h_mae if not math.isnan(sig_h_mae) else 10.0
        zc_h_safe = zc_h_mae if not math.isnan(zc_h_mae) else 10.0
        zc_t_safe = zc_t_mae if not math.isnan(zc_t_mae) else 10.0

        robust_score = w_zc_t * zc_t_safe + w_zc_h * zc_h_safe + w_sig_h * sig_h_safe + sample_penalty + nan_penalty

        pass_min_samples = int(sig_samples >= min_sig_samples and zc_samples >= min_zc_samples)
        all_metrics_valid = int(not (math.isnan(sig_h_mae) or math.isnan(zc_h_mae) or math.isnan(zc_t_mae)))

        row = {
            "case": idx,
            "sig_probe_mode": probe_mode,
            "sig_window_sec": sig_w,
            "zc_series_mode": zc_mode,
            "zc_min_period": zc_min,
            "zc_max_period": zc_max,
            "sig_samples": sig_samples,
            "zc_samples": zc_samples,
            "sig_h_mae_m": sig_h_mae,
            "zc_h_mae_m": zc_h_mae,
            "zc_t_mae_s": zc_t_mae,
            "robust_score": robust_score,
            "sample_penalty": sample_penalty,
            "nan_penalty": nan_penalty,
            "pass_min_samples": pass_min_samples,
            "all_metrics_valid": all_metrics_valid,
            "case_dir": str(case),
        }
        results.append(row)

        print(
            f"[{idx}/{len(combos)}] score={robust_score:.4f} "
            f"zc_t={zc_t_mae:.4f} zc_h={zc_h_mae:.4f} sig_h={sig_h_mae:.4f} "
            f"samples(sig,zc)=({sig_samples},{zc_samples})"
        )

    results_sorted = sorted(results, key=lambda r: r["robust_score"])
    valid_rows = [r for r in results_sorted if r["pass_min_samples"] == 1 and r["all_metrics_valid"] == 1]

    out_csv = base / "scan_results_robust.csv"
    with out_csv.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(results_sorted[0].keys()))
        w.writeheader()
        w.writerows(results_sorted)

    best_overall = results_sorted[0]
    best_valid = valid_rows[0] if valid_rows else None

    out_txt = base / "best_params_robust.txt"
    with out_txt.open("w") as f:
        f.write("Best overall (with penalties)\n")
        for k, v in best_overall.items():
            f.write(f"{k}: {v}\n")
        f.write("\nBest valid (pass min samples + non-NaN)\n")
        if best_valid is None:
            f.write("NONE\n")
        else:
            for k, v in best_valid.items():
                f.write(f"{k}: {v}\n")

    print("SCAN_DIR", base)
    print("SCAN_CSV", out_csv)
    print("BEST_TXT", out_txt)
    if best_valid is None:
        print("BEST_VALID_CASE", "NONE")
    else:
        print("BEST_VALID_CASE", best_valid["case"])
        print("BEST_VALID_SCORE", best_valid["robust_score"])
        print(
            "BEST_VALID_PARAMS",
            best_valid["sig_probe_mode"],
            best_valid["sig_window_sec"],
            best_valid["zc_series_mode"],
            best_valid["zc_min_period"],
            best_valid["zc_max_period"],
        )


if __name__ == "__main__":
    main()
