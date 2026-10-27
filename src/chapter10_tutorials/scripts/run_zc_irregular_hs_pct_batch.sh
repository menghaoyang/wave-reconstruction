#!/usr/bin/env bash
set -euo pipefail

source /home/ouc/catkin_ws/.venv/bin/activate
source /home/ouc/catkin_ws/devel/setup.bash
source /home/ouc/catkin_ws/src/chapter10_tutorials/scripts/common_launch_runner.sh
export PATH="/home/ouc/catkin_ws/.venv/bin:$PATH"

run_sec="${1:-1200}"
common_require_int "run_sec" "$run_sec"

method="${METHOD:-fft}"
reconstruction_method="${RECONSTRUCTION_METHOD:-$method}"
sig_enable="${SIG_ENABLE:-false}"
zc_enable="${ZC_ENABLE:-true}"
gen_enable="${GEN_ENABLE:-true}"
csv_prefix_override="${CSV_PREFIX:-}"

python_bin="/home/ouc/catkin_ws/.venv/bin/python3"
if [[ ! -x "$python_bin" ]]; then
  python_bin="$(command -v python3 || true)"
fi
if [[ -z "$python_bin" ]]; then
  echo "python3 not found" >&2
  exit 3
fi

cases=(
  "low|Low Sea State|220.0|220.0|[[0.10,47.0,5.5,-6.0,0.0],[0.08,39.0,5.0,8.0,0.0],[0.07,30.0,4.4,3.0,0.0],[0.06,58.0,6.1,-12.0,0.0],[0.05,70.0,6.7,10.0,0.0]]"
  "mid|Medium Sea State|220.0|220.0|[[0.18,100.0,8.0,18.0,0.0],[0.15,81.0,7.2,25.0,0.0],[0.13,125.0,9.0,12.0,0.0],[0.11,156.0,10.0,30.0,0.0],[0.10,64.0,6.4,5.0,0.0],[0.09,196.0,11.2,22.0,0.0]]"
  "high|High Sea State|260.0|260.0|[[0.28,156.0,10.0,-28.0,0.0],[0.24,125.0,9.0,-35.0,0.0],[0.22,196.0,11.2,-20.0,0.0],[0.18,225.0,12.0,-40.0,0.0],[0.16,100.0,8.0,-15.0,0.0],[0.14,64.0,6.4,-5.0,0.0]]"
)

# Random point-cloud sampling settings (all sea states).
gen_random_sampling="true"
gen_resample_each_frame="true"
gen_sampling_mode="mixture"
gen_n_points="20000"
gen_sample_seed="42"
gen_phase_random="true"
gen_phase_seed="1"
gen_mixture_ratio="0.7"
gen_gaussian_truncate="true"

run_tag="$(date +%Y%m%d_%H%M%S)"
out_dir="/home/ouc/catkin_ws/wave_eval/zc_cmp_irregular_hs_pct_${run_tag}"
summary_csv="$out_dir/zc_summary.csv"
mkdir -p "$out_dir"

echo "case_id,case_label,run_sec,stats_rows,h_mean,h_rmse,h_med,pass_rate,plot_png,stats_csv,samples_csv,context_txt,background_md,launch_log" > "$summary_csv"

echo "output_dir=$out_dir"
echo "summary=$summary_csv"

write_background() {
  local case_id="$1"
  local case_label="$2"
  local components="$3"
  local out_md="$4"

  "$python_bin" - "$case_id" "$case_label" "$components" "$run_sec" "$out_md" <<'PY'
import ast
import math
import sys

import numpy as np

case_id, case_label, components_raw, run_sec, out_md = sys.argv[1:6]
components = ast.literal_eval(components_raw)

energies = [0.5 * float(c[0]) * float(c[0]) for c in components]
m0 = float(sum(energies))
hs_spec = 4.0 * math.sqrt(m0) if m0 > 0.0 else float("nan")

max_period = max(float(c[2]) for c in components if float(c[2]) > 0.0)
t_span = max(120.0, float(run_sec), 8.0 * max_period)
dt = 0.05
n_samples = int(t_span / dt) + 1
max_samples = 200000
if n_samples > max_samples:
    n_samples = max_samples
    dt = t_span / float(max_samples)

t = np.linspace(0.0, t_span, n_samples, endpoint=False, dtype=float)
eta = np.zeros_like(t)
for comp in components:
    amp, _wl, period, _dir_deg, phase0 = [float(v) for v in comp]
    if period <= 1e-9:
        continue
    omega = 2.0 * math.pi / period
    eta += amp * np.sin(-omega * t + phase0)

cross = np.where((eta[:-1] < 0.0) & (eta[1:] >= 0.0))[0]
wave_heights = []
for i in range(int(cross.size) - 1):
    s = int(cross[i]) + 1
    e = int(cross[i + 1]) + 1
    if e - s < 2:
        continue
    seg = eta[s : e + 1]
    h = float(np.max(seg) - np.min(seg))
    if np.isfinite(h) and h > 0.0:
        wave_heights.append(h)
if wave_heights:
    hs_arr = np.sort(np.asarray(wave_heights, dtype=float))[::-1]
    n_top = max(1, int(math.ceil(hs_arr.size / 3.0)))
    hs_h13 = float(np.mean(hs_arr[:n_top]))
else:
    hs_h13 = float("nan")

idx_peak = int(max(range(len(energies)), key=lambda i: energies[i])) if energies else 0
tp_peak = float(components[idx_peak][2]) if components else float("nan")

dirs = np.radians(np.asarray([float(c[3]) for c in components], dtype=float)) if components else np.asarray([0.0])
if energies:
    c = float(np.sum(np.asarray(energies) * np.cos(dirs)))
    s = float(np.sum(np.asarray(energies) * np.sin(dirs)))
    dir_mean = float(math.degrees(math.atan2(s, c)))
else:
    dir_mean = float("nan")


def fmt(v):
    if v is None:
        return "nan"
    try:
        fv = float(v)
    except Exception:
        return "nan"
    if not np.isfinite(fv):
        return "nan"
    return f"{fv:.6f}"


lines = []
lines.append(f"# Sea State Background - {case_id} ({case_label})")
lines.append("")
lines.append("## Evaluation Setup")
lines.append(f"- Duration: {run_sec} s (20 min target = 1200 s)")
lines.append("- Reconstruction validation: ZC")
lines.append("- Plot layout: sig_attachment_hs_pct")
lines.append("")
lines.append("## Generator Background")
lines.append("- Wave model: multi-component irregular wave")
lines.append("- Point cloud mode: random sampling, resample each frame")
lines.append("- Sampling params: mode=mixture, n_points=20000, sample_seed=42, phase_random=true, phase_seed=1, mixture_ratio=0.7, gaussian_truncate=true")
lines.append("- Sea-state truth derived from generator components:")
lines.append(f"  - Hs_spec (spectral): {fmt(hs_spec)} m")
lines.append(f"  - Hs_h13 (time-domain H1/3): {fmt(hs_h13)} m")
lines.append(f"  - Tp_peak: {fmt(tp_peak)} s")
lines.append(f"  - Dir_mean (energy-weighted): {fmt(dir_mean)} deg")
lines.append(f"  - m0: {fmt(m0)} m^2")
lines.append("")
lines.append("### Components")
lines.append("| idx | amp (m) | wavelength (m) | period (s) | dir (deg) | phase0 (rad) | energy | share (%) |")
lines.append("|---:|---:|---:|---:|---:|---:|---:|---:|")
for idx, comp in enumerate(components, start=1):
    amp, wl, per, deg, ph = [float(v) for v in comp]
    e = 0.5 * amp * amp
    share = (e / m0 * 100.0) if m0 > 0.0 else float("nan")
    lines.append(
        f"| {idx} | {amp:.6f} | {wl:.6f} | {per:.6f} | {deg:.6f} | {ph:.6f} | {e:.6f} | {share:.2f} |"
    )
lines.append("")
lines.append("## Reconstruction Background (ZC)")
lines.append("- Launch method: method=fft, reconstruction_method=fft (ZC branch enabled)")
lines.append("- ZC topic: /wave/params_zc, fields=[Hs_h13, Tp, Hm0_spec, n_waves, valid_probes]")
lines.append("- Evaluator: eval_mode=sig, est_topic=/wave/params_zc")
lines.append("- Truth mode: spectral (generator Hs_spec)")
lines.append("- Est height for metric and panel-4: index=0 (Hs_h13 from ZC)")
lines.append("- ZC core params (defaults):")
lines.append("  - zc_window_sec=600.0, zc_publish_period=1.0, zc_use_all_frames=true")
lines.append("  - zc_min_period=2.0, zc_max_period=20.0, zc_tp_mean_coeff=1.2")
lines.append("  - zc_min_waves=20, zc_min_waves_adaptive=true")
lines.append("  - zc_probe_radii=[0.5,1.0], zc_probe_min_points=4")
lines.append("  - zc_fusion_mode=adaptive, zc_trim_ratio=0.2, zc_hs_median_window=3")
lines.append("")
lines.append("## Plot Definitions")
lines.append("- Panel 1: generator Hs_spec + generator Hs_h13 + reconstruction Hs_h13 + reconstruction Hm0_spec")
lines.append("- Panel 4: ((Hs_recon_h13 - Hs_gen_spec) / Hs_gen_spec) * 100%")

with open(out_md, "w", encoding="utf-8") as f:
    f.write("\n".join(lines) + "\n")
PY
}

run_one_case() {
  local case_id="$1"
  local case_label="$2"
  local gen_len="$3"
  local proc_x="$4"
  local components="$5"
  local idx="$6"

  local case_dir="$out_dir/$case_id"
  mkdir -p "$case_dir"

  local prefix_default="${case_id}_zc_${run_tag}"
  local prefix="${csv_prefix_override:-$prefix_default}"
  local launch_log="$case_dir/${prefix}.launch.log"
  local roscore_log="$case_dir/${prefix}.roscore.log"
  local stats_csv="$case_dir/${prefix}_stats.csv"
  local samples_csv="$case_dir/${prefix}_samples.csv"
  local plot_png="$case_dir/${prefix}_summary.png"
  local context_txt="$case_dir/${prefix}_context.txt"
  local background_md="$case_dir/sea_state_background.md"

  write_background "$case_id" "$case_label" "$components" "$background_md"

  local ros_port=$((14100 + idx))
  local master_uri="http://127.0.0.1:${ros_port}"

  echo "=== START case=$case_id label=$case_label run_sec=$run_sec ==="
  echo "case_dir=$case_dir"

  roscore -p "$ros_port" > "$roscore_log" 2>&1 &
  local roscore_pid=$!
  local launch_pid=""

  cleanup_case() {
    if [[ -n "$launch_pid" ]]; then
      kill "$launch_pid" >/dev/null 2>&1 || true
      wait "$launch_pid" >/dev/null 2>&1 || true
    fi
    env ROS_MASTER_URI="$master_uri" rosnode kill /wave_reconstruction_csv_logger /wave_reconstruction_eval /livox_wave_processor /wave_irregular_publisher >/dev/null 2>&1 || true
    kill "$roscore_pid" >/dev/null 2>&1 || true
    wait "$roscore_pid" >/dev/null 2>&1 || true
  }

  local ok
  ok="$(common_wait_master_ready "$master_uri" 45)"
  if [[ "$ok" != "1" ]]; then
    echo "${case_id},${case_label},${run_sec},0,nan,nan,nan,nan,${plot_png},${stats_csv},${samples_csv},${context_txt},${background_md},${launch_log}" >> "$summary_csv"
    echo "[WARN] roscore not ready for case=$case_id"
    cleanup_case
    return 0
  fi

  timeout --signal=TERM "${run_sec}s" \
    env ROS_MASTER_URI="$master_uri" ROS_HOSTNAME=127.0.0.1 \
    roslaunch chapter10_tutorials wave_reconstruction_eval.launch \
    method:="$method" reconstruction_method:="$reconstruction_method" \
    sig_enable:="$sig_enable" zc_enable:="$zc_enable" gen_enable:="$gen_enable" \
    eval_mode:=sig est_topic:=/wave/params_zc \
    eval_sig_truth_mode:=spectral \
    eval_sig_est_height_mode:=index \
    eval_sig_est_height_index:=0 \
    enable_eval_node:=true enable_csv_logger:=true enable_eval_plots:=true \
    eval_plot_layout:=sig_attachment_hs_pct \
    eval_plot_show_gen_h13_truth:=true \
    eval_plot_show_recon_hm0:=true \
    eval_plot_recon_h_index:=0 \
    eval_plot_recon_hm0_topic:=/wave/params_zc \
    eval_plot_recon_hm0_index:=2 \
    eval_plot_period_compare_enable:=true \
    eval_plot_recon_period_topic:=/wave/params_zc \
    eval_plot_recon_period_index:=1 \
    csv_output_dir:="$case_dir" csv_use_timestamp_dir:=false csv_prefix:="$prefix" \
    gen_use_components_arg:=true gen_components:="$components" \
    gen_length_x:="$gen_len" proc_x_max:="$proc_x" \
    gen_random_sampling:="$gen_random_sampling" \
    gen_resample_each_frame:="$gen_resample_each_frame" \
    gen_sampling_mode:="$gen_sampling_mode" \
    gen_n_points:="$gen_n_points" \
    gen_sample_seed:="$gen_sample_seed" \
    gen_phase_random:="$gen_phase_random" \
    gen_phase_seed:="$gen_phase_seed" \
    gen_mixture_ratio:="$gen_mixture_ratio" \
    gen_gaussian_truncate:="$gen_gaussian_truncate" \
    > "$launch_log" 2>&1 &
  launch_pid=$!

  wait "$launch_pid" >/dev/null 2>&1 || true
  sleep 2

  local stats_rows=0
  local h_mean="nan"
  local h_rmse="nan"
  local h_med="nan"
  local pass_rate="nan"

  if [[ -f "$stats_csv" ]]; then
    stats_rows="$(awk 'END{print (NR>0?NR-1:0)}' "$stats_csv")"
    read h_mean h_rmse h_med pass_rate <<<"$(awk -F',' 'NR>1{last=$0} END{if(last!=""){split(last,a,","); printf "%.6f %.6f %.6f %.6f", a[5],a[6],a[7],a[11]} else {printf "nan nan nan nan"}}' "$stats_csv")"
  fi

  echo "${case_id},${case_label},${run_sec},${stats_rows},${h_mean},${h_rmse},${h_med},${pass_rate},${plot_png},${stats_csv},${samples_csv},${context_txt},${background_md},${launch_log}" >> "$summary_csv"

  echo "--- DONE case=$case_id stats_rows=$stats_rows h_rmse=$h_rmse plot=$plot_png ---"
  cleanup_case
}

idx=0
for c in "${cases[@]}"; do
  IFS='|' read -r case_id case_label gen_len proc_x components <<< "$c"
  run_one_case "$case_id" "$case_label" "$gen_len" "$proc_x" "$components" "$idx"
  idx=$((idx + 1))
  sleep 2
done

echo "All ZC cases finished."
echo "summary=$summary_csv"
echo "output_dir=$out_dir"
