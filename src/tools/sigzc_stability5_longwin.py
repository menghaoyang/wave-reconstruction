#!/usr/bin/env python3
import bisect
import csv
import math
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
            pass


def mean_var(values):
    if not values:
        return float("nan"), float("nan")
    if len(values) == 1:
        return values[0], 0.0
    return statistics.mean(values), statistics.pvariance(values)


def main():
    base = Path('/home/ouc/catkin_ws/wave_eval') / f"sigzc_stability5_longwin_{time.strftime('%Y%m%d_%H%M%S')}"
    base.mkdir(parents=True, exist_ok=True)

    runs = 5
    capture_secs = 300
    warmup_secs = 8

    probe_mode = 'grid'
    sig_w = 180.0
    zc_mode = 'median'
    zc_min = 2.0
    zc_max = 20.0

    min_sig = 5
    min_zc = 5
    w_t = 5.0
    w_hz = 1.5
    w_hs = 1.0

    rows = []
    for i in range(1, runs + 1):
        rdir = base / f"run_{i:02d}"
        rdir.mkdir(exist_ok=True)
        run_log = rdir / "run.log"

        p_launch = p_sum = p_sig = p_zc = None
        f_sum = f_sig = f_zc = None

        with run_log.open("w") as log:
            launch_cmd = [
                "roslaunch", "chapter10_tutorials", "wave_reconstruction_eval.launch",
                "method:=fft",
                f"csv_output_dir:={rdir}",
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
                f_sum = (rdir / "summary_gen.csv").open("w")
                f_sig = (rdir / "params_sig.csv").open("w")
                f_zc = (rdir / "params_zc.csv").open("w")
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

        summary = load_csv(rdir / "summary_gen.csv")
        sig = load_csv(rdir / "params_sig.csv")
        zc = load_csv(rdir / "params_zc.csv")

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

        sample_penalty = max(0, min_sig - sig_samples) * 25 + max(0, min_zc - zc_samples) * 25
        nan_penalty = (int(math.isnan(sig_h_mae)) + int(math.isnan(zc_h_mae)) + int(math.isnan(zc_t_mae))) * 200
        sig_safe = sig_h_mae if not math.isnan(sig_h_mae) else 10.0
        zc_h_safe = zc_h_mae if not math.isnan(zc_h_mae) else 10.0
        zc_t_safe = zc_t_mae if not math.isnan(zc_t_mae) else 10.0
        robust_score = w_t * zc_t_safe + w_hz * zc_h_safe + w_hs * sig_safe + sample_penalty + nan_penalty

        row = {
            "run": i,
            "sig_samples": sig_samples,
            "zc_samples": zc_samples,
            "sig_h_mae_m": sig_h_mae,
            "zc_h_mae_m": zc_h_mae,
            "zc_t_mae_s": zc_t_mae,
            "robust_score": robust_score,
            "pass_min_samples": int(sig_samples >= min_sig and zc_samples >= min_zc),
            "run_dir": str(rdir),
        }
        rows.append(row)
        print(
            f"[run {i}/{runs}] score={robust_score:.4f} "
            f"sig={sig_h_mae:.4f} zc_h={zc_h_mae:.4f} zc_t={zc_t_mae:.4f} "
            f"samples=({sig_samples},{zc_samples})"
        )

    out_csv = base / "stability_runs.csv"
    with out_csv.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)

    sig_mean, sig_var = mean_var([r["sig_h_mae_m"] for r in rows])
    zh_mean, zh_var = mean_var([r["zc_h_mae_m"] for r in rows])
    zt_mean, zt_var = mean_var([r["zc_t_mae_s"] for r in rows])
    sc_mean, sc_var = mean_var([r["robust_score"] for r in rows])

    valid = [r for r in rows if r["pass_min_samples"] == 1]
    sig_v_mean, sig_v_var = mean_var([r["sig_h_mae_m"] for r in valid])
    zh_v_mean, zh_v_var = mean_var([r["zc_h_mae_m"] for r in valid])
    zt_v_mean, zt_v_var = mean_var([r["zc_t_mae_s"] for r in valid])
    sc_v_mean, sc_v_var = mean_var([r["robust_score"] for r in valid])

    out_txt = base / "stability_summary.txt"
    with out_txt.open("w") as f:
        f.write("Stability summary (5 runs, long window)\n")
        f.write(f"params: sig_probe_mode={probe_mode}, sig_window_sec={sig_w}, zc_series_mode={zc_mode}, zc_min_period={zc_min}, zc_max_period={zc_max}\n")
        f.write(f"capture_secs={capture_secs}, warmup_secs={warmup_secs}\n")
        f.write(f"all_runs sig_h_mae mean={sig_mean} var={sig_var}\n")
        f.write(f"all_runs zc_h_mae mean={zh_mean} var={zh_var}\n")
        f.write(f"all_runs zc_t_mae mean={zt_mean} var={zt_var}\n")
        f.write(f"all_runs robust_score mean={sc_mean} var={sc_var}\n")
        f.write(f"pass_min_samples_count={len(valid)}/{runs}\n")
        f.write(f"valid_only sig_h_mae mean={sig_v_mean} var={sig_v_var} n={len(valid)}\n")
        f.write(f"valid_only zc_h_mae mean={zh_v_mean} var={zh_v_var} n={len(valid)}\n")
        f.write(f"valid_only zc_t_mae mean={zt_v_mean} var={zt_v_var} n={len(valid)}\n")
        f.write(f"valid_only robust_score mean={sc_v_mean} var={sc_v_var} n={len(valid)}\n")

    print("OUT_DIR", base)
    print("RUNS_CSV", out_csv)
    print("SUMMARY_TXT", out_txt)
    print("PASS_COUNT", f"{len(valid)}/{runs}")
    print("ALL_MEAN_VAR zc_t_mae", zt_mean, zt_var)
    print("VALID_MEAN_VAR zc_t_mae", zt_v_mean, zt_v_var, "n", len(valid))


if __name__ == "__main__":
    main()
