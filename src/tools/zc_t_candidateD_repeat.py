#!/usr/bin/env python3
import bisect
import csv
import math
import statistics
import subprocess
import time
from pathlib import Path


def to_floats(row):
    vals=[]
    for x in row:
        try: vals.append(float(x))
        except: pass
    return vals


def load_csv(path):
    if (not path.exists()) or path.stat().st_size==0:
        return []
    out=[]
    with path.open('r', newline='') as f:
        rd=csv.reader(f); next(rd, None)
        for row in rd:
            vals=to_floats(row)
            if vals: out.append(vals)
    return out


def nearest(gt_t, gt_v, t):
    i=bisect.bisect_left(gt_t,t)
    if i<=0: return gt_v[0]
    if i>=len(gt_t): return gt_v[-1]
    l=i-1
    return gt_v[l] if abs(t-gt_t[l])<=abs(t-gt_t[i]) else gt_v[i]


def mae(arr):
    return (sum(abs(v) for v in arr)/len(arr)) if arr else float('nan')


def safe_terminate(p):
    if p and p.poll() is None:
        try:
            p.terminate(); p.wait(timeout=5)
        except:
            try: p.kill()
            except: pass


def main():
    base = Path('/home/ouc/catkin_ws/wave_eval') / f"zc_t_candidateD_{time.strftime('%Y%m%d_%H%M%S')}"
    base.mkdir(parents=True, exist_ok=True)

    repeats=3
    capture_secs=120
    warmup_secs=8

    vals=[]
    samples=[]
    for i in range(1,repeats+1):
        rdir=base/f'run_{i:02d}'
        rdir.mkdir(exist_ok=True)
        p_launch=p_sum=p_zc=None
        f_sum=f_zc=None
        with (rdir/'run.log').open('w') as log:
            cmd=[
                'roslaunch','chapter10_tutorials','wave_reconstruction_eval.launch',
                'method:=fft',
                f'csv_output_dir:={rdir}',
                'csv_use_timestamp_dir:=false',
                'csv_prefix:=eval',
                'livox_wave_processor/sig_probe_mode:=grid',
                'livox_wave_processor/sig_window_sec:=180.0',
                'livox_wave_processor/zc_min_period:=2.0',
                'livox_wave_processor/zc_max_period:=20.0',
                'livox_wave_processor/zc_series_mode:=median',
                'livox_wave_processor/zc_smooth_window:=5',
            ]
            p_launch=subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT)
            try:
                time.sleep(warmup_secs)
                f_sum=(rdir/'summary_gen.csv').open('w')
                f_zc=(rdir/'params_zc.csv').open('w')
                p_sum=subprocess.Popen(['rostopic','echo','-p','/wave/summary_gen'], stdout=f_sum, stderr=subprocess.DEVNULL)
                p_zc=subprocess.Popen(['rostopic','echo','-p','/wave/params_zc'], stdout=f_zc, stderr=subprocess.DEVNULL)
                time.sleep(capture_secs)
            finally:
                safe_terminate(p_sum); safe_terminate(p_zc); safe_terminate(p_launch)
                for fp in (f_sum,f_zc):
                    try:
                        if fp: fp.close()
                    except: pass

        summary=load_csv(rdir/'summary_gen.csv')
        zc=load_csv(rdir/'params_zc.csv')
        gt_t=[]; gt_tp=[]
        for r in summary:
            if len(r)>=4:
                gt_t.append(r[0]); gt_tp.append(r[-2])
        zc_et=[]
        if gt_t:
            for r in zc:
                if len(r)>=3:
                    zc_et.append(r[-1]-nearest(gt_t,gt_tp,r[0]))
        zt=mae(zc_et)
        vals.append(zt)
        samples.append(len(zc_et))
        print(f"[D {i}/{repeats}] zc_t_mae={zt:.4f} samples={len(zc_et)}")

    valid=[v for v in vals if not math.isnan(v)]
    mean_all = statistics.mean(vals) if vals else float('nan')
    mean_valid = statistics.mean(valid) if valid else float('nan')
    var_valid = statistics.pvariance(valid) if len(valid)>1 else (0.0 if len(valid)==1 else float('nan'))

    out=base/'summary.txt'
    with out.open('w') as f:
        f.write(f'vals={vals}\n')
        f.write(f'samples={samples}\n')
        f.write(f'mean_all={mean_all}\n')
        f.write(f'mean_valid={mean_valid}\n')
        f.write(f'var_valid={var_valid}\n')
        f.write(f'valid_count={len(valid)}/{repeats}\n')
        f.write(f'target_met_mean_valid_lt_1p5={int((not math.isnan(mean_valid)) and mean_valid<1.5)}\n')

    print('OUT_DIR', base)
    print('SUMMARY', out)
    print('MEAN_VALID', mean_valid)
    print('VAR_VALID', var_valid)
    print('VALID_COUNT', f'{len(valid)}/{repeats}')
    print('TARGET_MET', int((not math.isnan(mean_valid)) and mean_valid<1.5))


if __name__ == '__main__':
    main()
