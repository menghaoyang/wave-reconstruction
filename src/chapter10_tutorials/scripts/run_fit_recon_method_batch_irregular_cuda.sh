#!/usr/bin/env bash
set -euo pipefail

source /home/ouc/catkin_ws/.venv/bin/activate
source /home/ouc/catkin_ws/devel/setup.bash
source /home/ouc/catkin_ws/src/chapter10_tutorials/scripts/common_launch_runner.sh
export PATH="/home/ouc/catkin_ws/.venv/bin:$PATH"

run_sec="${1:-600}"
frame_cmp_enable="${FRAME_COMPARE_ENABLE:-true}"
frame_cmp_save_png="${FRAME_COMPARE_SAVE_PNG:-true}"
frame_cmp_delay_sec="${FRAME_COMPARE_DELAY_SEC:-20}"
frame_cmp_timeout_sec="${FRAME_COMPARE_TIMEOUT_SEC:-30}"
frame_cmp_max_points="${FRAME_COMPARE_MAX_POINTS:-0}"
frame_cmp_plane="${FRAME_COMPARE_PLANE:-xz}"
frame_cmp_z_align="${FRAME_COMPARE_Z_ALIGN:-median}"
frame_cmp_script="/home/ouc/catkin_ws/src/chapter10_tutorials/scripts/capture_wave_frame_comparison.py"
rviz_compare_enable="${RVIZ_COMPARE_ENABLE:-true}"
rviz_compare_delay_sec="${RVIZ_COMPARE_DELAY_SEC:-8}"
rviz_compare_hold_sec="${RVIZ_COMPARE_HOLD_SEC:-0}"
rviz_config="/home/ouc/catkin_ws/src/chapter10_tutorials/rviz/wave_fit_surface_view.rviz"
fit_only_mode="${FIT_ONLY_MODE:-true}"
gen_enable="${GEN_ENABLE:-true}"
sig_enable="${SIG_ENABLE:-false}"
zc_enable="${ZC_ENABLE:-false}"
enable_eval_node="${ENABLE_EVAL_NODE:-false}"
enable_csv_logger="${ENABLE_CSV_LOGGER:-false}"
enable_eval_plots="${ENABLE_EVAL_PLOTS:-false}"
udp_enable="${UDP_ENABLE:-false}"

common_require_int "run_sec" "$run_sec"
for v in "$frame_cmp_delay_sec" "$frame_cmp_timeout_sec" "$frame_cmp_max_points" "$rviz_compare_delay_sec" "$rviz_compare_hold_sec"; do
  common_require_int "FRAME_COMPARE_*" "$v"
done
if [[ "$frame_cmp_z_align" != "none" && "$frame_cmp_z_align" != "median" && "$frame_cmp_z_align" != "mean" ]]; then
  echo "FRAME_COMPARE_Z_ALIGN must be one of: none|median|mean, got: $frame_cmp_z_align" >&2
  exit 2
fi
if [[ "$rviz_compare_enable" != "true" && "$rviz_compare_enable" != "false" ]]; then
  echo "RVIZ_COMPARE_ENABLE must be true|false, got: $rviz_compare_enable" >&2
  exit 2
fi

python_bin="/home/ouc/catkin_ws/.venv/bin/python3"
if [[ ! -x "$python_bin" ]]; then
  echo "python3 not found in venv: $python_bin" >&2
  exit 3
fi
if [[ ! -f "$frame_cmp_script" ]]; then
  echo "frame compare script not found: $frame_cmp_script" >&2
  exit 3
fi
if [[ "$rviz_compare_enable" == "true" && ! -f "$rviz_config" ]]; then
  echo "rviz config not found: $rviz_config" >&2
  exit 3
fi

if ! "$python_bin" - <<'PY'
import sys

try:
    import torch
except Exception as exc:
    print(f"[ERROR] failed to import torch: {exc}")
    sys.exit(1)

available = bool(torch.cuda.is_available())
name = torch.cuda.get_device_name(0) if available else "N/A"
print(f"[CUDA-CHECK] torch={torch.__version__} cuda_available={available} device={name}")
if not available:
    sys.exit(1)
PY
then
  echo "CUDA is required for neural_cuda benchmark but not available." >&2
  exit 4
fi

method_pairs=(
  "fft:fft"
  "grid:grid"
  "mls:mls"
  "neural_cuda:neural"
  "poisson:poisson"
  "spec_ls:spec_ls"
)

cases=(
  "low|Low Sea State|220.0|220.0|[[0.10,47.0,5.5,-6.0,0.0],[0.08,39.0,5.0,8.0,0.0],[0.07,30.0,4.4,3.0,0.0],[0.06,58.0,6.1,-12.0,0.0],[0.05,70.0,6.7,10.0,0.0]]"
  "mid|Medium Sea State|220.0|220.0|[[0.18,100.0,8.0,18.0,0.0],[0.15,81.0,7.2,25.0,0.0],[0.13,125.0,9.0,12.0,0.0],[0.11,156.0,10.0,30.0,0.0],[0.10,64.0,6.4,5.0,0.0],[0.09,196.0,11.2,22.0,0.0]]"
  "high|High Sea State|260.0|260.0|[[0.28,156.0,10.0,-28.0,0.0],[0.24,125.0,9.0,-35.0,0.0],[0.22,196.0,11.2,-20.0,0.0],[0.18,225.0,12.0,-40.0,0.0],[0.16,100.0,8.0,-15.0,0.0],[0.14,64.0,6.4,-5.0,0.0]]"
)

# Irregular point-cloud sampling settings for all sea states.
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
out_dir="/home/ouc/catkin_ws/wave_eval/fit_cmp_irregular_cuda_${run_tag}"
plot_script="/home/ouc/catkin_ws/src/chapter10_tutorials/scripts/plot_fit_recon_method_results.py"

mkdir -p "$out_dir"
summary_csv="$out_dir/fit_speed_summary_all.csv"
echo "case_id,case_label,method,run_sec,err_rows,rmse_mean,mae_mean,med_mean,time_rows,analyze_ms_mean,total_ms_mean,total_fps_mean,frame_cmp_png,frame_cmp_html,frame_cmp_log,rviz_log,launch_log,err_csv,timing_csv" > "$summary_csv"

echo "output_dir=$out_dir"
echo "summary=$summary_csv"
echo "frame_cmp_enable=$frame_cmp_enable"
echo "frame_cmp_save_png=$frame_cmp_save_png"
echo "frame_cmp_max_points=$frame_cmp_max_points"
echo "frame_cmp_plane=$frame_cmp_plane"
echo "frame_cmp_z_align=$frame_cmp_z_align"
echo "rviz_compare_enable=$rviz_compare_enable"
echo "rviz_compare_delay_sec=$rviz_compare_delay_sec"
echo "rviz_compare_hold_sec=$rviz_compare_hold_sec"
echo "rviz_config=$rviz_config"

auto_collect_sec="$run_sec"
if (( auto_collect_sec > 5 )); then
  auto_collect_sec=$((auto_collect_sec - 5))
fi
if (( auto_collect_sec < 1 )); then
  auto_collect_sec=1
fi

emit_plots() {
  local case_id="${1:-}"
  if [[ -n "$case_id" ]]; then
    "$python_bin" "$plot_script" --summary-csv "$summary_csv" --output-dir "$out_dir" --case-id "$case_id"
  else
    "$python_bin" "$plot_script" --summary-csv "$summary_csv" --output-dir "$out_dir"
  fi
}

run_one_method() {
  local case_id="$1"
  local case_label="$2"
  local method_label="$3"
  local launch_method="$4"
  local case_dir="$5"
  local gen_len="$6"
  local proc_x="$7"
  local components="$8"
  local ros_port="$9"

  local prefix="${case_id}_${method_label}_${run_tag}"
  local launch_log="$case_dir/${prefix}.launch.log"
  local roscore_log="$case_dir/${prefix}.roscore.log"
  local frame_cmp_png="$case_dir/${prefix}_frame_compare.png"
  local frame_cmp_html="$case_dir/${prefix}_frame_compare_interactive.html"
  local frame_cmp_log="$case_dir/${prefix}_frame_compare.log"
  local rviz_log="$case_dir/${prefix}_rviz.log"
  local err_csv="$case_dir/${prefix}_reconstruction_error.csv"
  local timing_csv="$case_dir/${prefix}_timing.csv"

  local master_uri="http://127.0.0.1:${ros_port}"

  roscore -p "$ros_port" > "$roscore_log" 2>&1 &
  local roscore_pid=$!
  local launch_pid=""
  local err_pid=""
  local timing_pid=""
  local rviz_pid=""
  local rviz_killer_pid=""

  cleanup_local() {
    if [[ -n "$err_pid" ]]; then
      kill "$err_pid" >/dev/null 2>&1 || true
      wait "$err_pid" >/dev/null 2>&1 || true
    fi
    if [[ -n "$timing_pid" ]]; then
      kill "$timing_pid" >/dev/null 2>&1 || true
      wait "$timing_pid" >/dev/null 2>&1 || true
    fi
    if [[ -n "$launch_pid" ]]; then
      kill "$launch_pid" >/dev/null 2>&1 || true
      wait "$launch_pid" >/dev/null 2>&1 || true
    fi
    if [[ -n "$rviz_killer_pid" ]]; then
      kill "$rviz_killer_pid" >/dev/null 2>&1 || true
      wait "$rviz_killer_pid" >/dev/null 2>&1 || true
    fi
    if [[ -n "$rviz_pid" ]]; then
      kill "$rviz_pid" >/dev/null 2>&1 || true
      wait "$rviz_pid" >/dev/null 2>&1 || true
    fi
    kill "$roscore_pid" >/dev/null 2>&1 || true
    wait "$roscore_pid" >/dev/null 2>&1 || true
  }
  trap cleanup_local RETURN

  local master_ok
  master_ok="$(common_wait_master_ready "$master_uri" 45)"
  if [[ "$master_ok" != "1" ]]; then
    echo "${case_id},${case_label},${method_label},${run_sec},0,nan,nan,nan,0,nan,nan,nan,${frame_cmp_png},${frame_cmp_html},${frame_cmp_log},${rviz_log},${launch_log},${err_csv},${timing_csv}" >> "$summary_csv"
    echo "[WARN] master not ready case=$case_id method=$method_label port=$ros_port"
    return 0
  fi

  timeout --signal=TERM "${run_sec}s" \
    env ROS_MASTER_URI="$master_uri" ROS_HOSTNAME=127.0.0.1 \
    roslaunch chapter10_tutorials wave_reconstruction_eval.launch \
    method:="$launch_method" reconstruction_method:="$launch_method" fit_only_mode:="$fit_only_mode" \
    sig_enable:="$sig_enable" zc_enable:="$zc_enable" gen_enable:="$gen_enable" \
    enable_eval_node:="$enable_eval_node" enable_csv_logger:="$enable_csv_logger" enable_eval_plots:="$enable_eval_plots" \
    udp_enable:="$udp_enable" \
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

  local err_ready=0
  local time_ready=0
  for _ in $(seq 1 180); do
    if env ROS_MASTER_URI="$master_uri" rostopic info /wave/reconstruction_error >/dev/null 2>&1; then
      err_ready=1
    fi
    if env ROS_MASTER_URI="$master_uri" rostopic info /wave/reconstruction_timing >/dev/null 2>&1; then
      time_ready=1
    fi
    if [[ "$err_ready" == "1" && "$time_ready" == "1" ]]; then
      break
    fi
    sleep 1
  done
  echo "topics_ready case=$case_id method=$method_label err=$err_ready timing=$time_ready port=$ros_port"

  if [[ "$rviz_compare_enable" == "true" ]]; then
    sleep "$rviz_compare_delay_sec"
    env ROS_MASTER_URI="$master_uri" ROS_HOSTNAME=127.0.0.1 \
      rviz -d "$rviz_config" > "$rviz_log" 2>&1 &
    rviz_pid=$!
    if (( rviz_compare_hold_sec > 0 )); then
      (
        sleep "$rviz_compare_hold_sec"
        kill "$rviz_pid" >/dev/null 2>&1 || true
      ) &
      rviz_killer_pid=$!
    fi
  fi

  if [[ "$err_ready" == "1" ]]; then
    timeout --signal=TERM "${auto_collect_sec}s" \
      env ROS_MASTER_URI="$master_uri" rostopic echo -p /wave/reconstruction_error > "$err_csv" 2>/dev/null &
    err_pid=$!
  fi
  if [[ "$time_ready" == "1" ]]; then
    timeout --signal=TERM "${auto_collect_sec}s" \
      env ROS_MASTER_URI="$master_uri" rostopic echo -p /wave/reconstruction_timing > "$timing_csv" 2>/dev/null &
    timing_pid=$!
  fi

  if [[ "$frame_cmp_enable" == "true" ]]; then
    sleep "$frame_cmp_delay_sec"
    frame_cmp_cmd=(
      env ROS_MASTER_URI="$master_uri" "$python_bin" "$frame_cmp_script"
      --title "${case_label} - ${method_label}"
      --output "$frame_cmp_png"
      --timeout "$frame_cmp_timeout_sec"
      --max-points "$frame_cmp_max_points"
      --plane "$frame_cmp_plane"
      --z-align "$frame_cmp_z_align"
    )
    if [[ "$frame_cmp_save_png" != "true" ]]; then
      frame_cmp_cmd+=(--no-png)
    fi
    if ! "${frame_cmp_cmd[@]}" > "$frame_cmp_log" 2>&1; then
      echo "[WARN] frame compare capture failed case=$case_id method=$method_label"
    fi
  fi

  wait "$launch_pid" >/dev/null 2>&1 || true
  if [[ -n "$err_pid" ]]; then
    wait "$err_pid" >/dev/null 2>&1 || true
  fi
  if [[ -n "$timing_pid" ]]; then
    wait "$timing_pid" >/dev/null 2>&1 || true
  fi

  local err_rows=0
  local rmse_mean="nan"
  local mae_mean="nan"
  local med_mean="nan"
  if [[ -f "$err_csv" ]]; then
    read err_rows rmse_mean mae_mean med_mean <<<"$(awk -F',' 'NR>1{n++; s1+=$(NF-3); s2+=$(NF-2); s3+=$(NF-1)} END{if(n>0) printf "%d %.6f %.6f %.6f",n,s1/n,s2/n,s3/n; else printf "0 nan nan nan"}' "$err_csv")"
  fi

  local time_rows=0
  local analyze_ms_mean="nan"
  local total_ms_mean="nan"
  local total_fps_mean="nan"
  if [[ -f "$timing_csv" ]]; then
    read time_rows analyze_ms_mean total_ms_mean total_fps_mean <<<"$(awk -F',' 'NR>1{n++; s1+=$(NF-7); s2+=$(NF-6); s3+=$(NF-4)} END{if(n>0) printf "%d %.6f %.6f %.6f",n,s1/n,s2/n,s3/n; else printf "0 nan nan nan"}' "$timing_csv")"
  fi

  local frame_cmp_png_record="$frame_cmp_png"
  if [[ "$frame_cmp_save_png" != "true" ]]; then
    frame_cmp_png_record=""
  fi

  echo "${case_id},${case_label},${method_label},${run_sec},${err_rows},${rmse_mean},${mae_mean},${med_mean},${time_rows},${analyze_ms_mean},${total_ms_mean},${total_fps_mean},${frame_cmp_png_record},${frame_cmp_html},${frame_cmp_log},${rviz_log},${launch_log},${err_csv},${timing_csv}" >> "$summary_csv"
  echo "--- DONE case=$case_id method=$method_label rmse_mean=$rmse_mean total_ms_mean=$total_ms_mean total_fps_mean=$total_fps_mean frame_cmp_html=$frame_cmp_html ---"
}

for c in "${cases[@]}"; do
  IFS='|' read -r case_id case_label gen_len proc_x components <<< "$c"
  case_dir="$out_dir/$case_id"
  mkdir -p "$case_dir"

  echo "=== START case=$case_id label=$case_label run_sec=$run_sec ==="
  echo "case_dir=$case_dir"

  method_idx=0
  for pair in "${method_pairs[@]}"; do
    IFS=':' read -r method_label launch_method <<< "$pair"
    ros_port=$((13000 + method_idx))
    echo "--- START case=$case_id method=$method_label (launch=$launch_method) run_sec=$run_sec ---"
    run_one_method "$case_id" "$case_label" "$method_label" "$launch_method" "$case_dir" "$gen_len" "$proc_x" "$components" "$ros_port"
    method_idx=$((method_idx + 1))
    sleep 1
  done

  emit_plots "$case_id"
  echo "=== CASE DONE case=$case_id label=$case_label ==="
done

emit_plots

echo "All cases finished."
echo "summary=$summary_csv"
echo "plots_dir=$out_dir"
