#!/usr/bin/env python3
import bisect
import csv
import statistics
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
    base = Path('/home/ouc/catkin_ws/wave_eval') / f"zc_t_top3_repeat_{time.strftime('%Y%m%d_%H%M%S')}"
    base.mkdir(parents=True, exist_ok=True)

    cands = [
        {'name': 'A', 'zc_min': 1.8, 'zc_max': 20.0, 'zc_mode': 'median', 'zc_smooth': 5},
        {'name': 'B', 'zc_min': 2.0, 'zc_max': 16.0, 'zc_mode': 'median', 'zc_smooth': 3},
        {'name': 'C', 'zc_min': 2.0, 'zc_max': 16.0, 'zc_mode': 'median', 'zc_smooth': 5},
    ]

    repeats = 3
    capture_secs = 120
    warmup_secs = 8

    rows = []

    for cand in cands:
        zc_t_vals = []
        zc_samples = []

        for i in range(1, repeats + 1):
            rdir = base / f"{cand['name']}_run_{i:02d}"
            rdir.mkdir(exist_ok=True)
            run_log = rdir / "run.log"

            p_launch = p_sum = p_zc = None
            f_sum = f_zc = None

            with run_log.open("w") as log:
                launch_cmd = [
                    "roslaunch", "chapter10_tutorials", "wave_reconstruction_eval.launch",
                    "method:=fft",
                    f"csv_output_dir:={rdir}",
                    "csv_use_timestamp_dir:=false",
                    "csv_prefix:=eval",
                    "livox_wave_processor/sig_probe_mode:=grid",
                    "livox_wave_processor/sig_window_sec:=180.0",
                    f"livox_wave_processor/zc_min_period:={cand['zc_min']}",
                    f"livox_wave_processor/zc_max_period:={cand['zc_max']}",
                    f"livox_wave_processor/zc_series_mode:={cand['zc_mode']}",
                    f"livox_wave_processor/zc_smooth_window:={cand['zc_smooth']}",
                ]
                p_launch = subprocess.Popen(launch_cmd, stdout=log, stderr=subprocess.STDOUT)

                try:
                    time.sleep(warmup_secs)
                    f_sum = (rdir / "summary_gen.csv").open("w")
                    f_zc = (rdir / "params_zc.csv").open("w")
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

            summary = load_csv(rdir / "summary_gen.csv")
            zc = load_csv(rdir / "params_zc.csv")

            gt_t, gt_tp = [], []
            for row in summary:
                if len(row) >= 4:
                    gt_t.append(row[0])
                    gt_tp.append(row[-2])

            zc_et = []
            if gt_t:
                for row in zc:
                    if len(row) >= 3:
                        zc_et.append(row[-1] - nearest(gt_t, gt_tp, row[0]))

            zc_t_mae = mae(zc_et)
            zc_t_vals.append(zc_t_mae)
            zc_samples.append(len(zc_et))

            print(f"[{cand['name']} {i}/{repeats}] zc_t_mae={zc_t_mae:.4f} samples={len(zc_et)}")

        mean = statistics.mean(zc_t_vals)
        var = statistics.pvariance(zc_t_vals) if len(zc_t_vals) > 1 else 0.0

        rows.append({
            "name": cand["name"],
            "zc_min_period": cand["zc_min"],
            "zc_max_period": cand["zc_max"],
            "zc_series_mode": cand["zc_mode"],
            "zc_smooth_window": cand["zc_smooth"],
            "zc_t_mean": mean,
            "zc_t_var": var,
            "samples_mean": statistics.mean(zc_samples),
            "target_met_mean_lt_1p5": int(mean < 1.5),
        })

    rows.sort(key=lambda x: x["zc_t_mean"])

    out_csv = base / "top3_repeat_summary.csv"
    with out_csv.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)

    best = rows[0]
    out_txt = base / "best_by_mean.txt"
    with out_txt.open("w") as f:
        for k, v in best.items():
            f.write(f"{k}: {v}\n")

    print("OUT_DIR", base)
    print("SUMMARY_CSV", out_csv)
    print("BEST_TXT", out_txt)
    print("BEST_MEAN", best["zc_t_mean"])
    print("BEST_TARGET_MET", best["target_met_mean_lt_1p5"])


if __name__ == "__main__":
    main()
