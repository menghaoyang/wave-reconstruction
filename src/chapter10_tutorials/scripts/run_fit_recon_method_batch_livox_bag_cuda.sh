#!/usr/bin/env bash
set -euo pipefail

source /home/ouc/catkin_ws/.venv/bin/activate
source /home/ouc/catkin_ws/devel/setup.bash
source /home/ouc/catkin_ws/src/chapter10_tutorials/scripts/common_launch_runner.sh
export PATH="/home/ouc/catkin_ws/.venv/bin:$PATH"

run_sec="${1:-600}"
bag_file="${2:-/home/ouc/catkin_ws/livox_split_1.bag}"
bag_rate="${BAG_RATE:-1.0}"
bag_start_sec="${BAG_START_SEC:-0}"
frame_cmp_enable="${FRAME_COMPARE_ENABLE:-true}"
frame_cmp_save_png="${FRAME_COMPARE_SAVE_PNG:-true}"
frame_cmp_delay_sec="${FRAME_COMPARE_DELAY_SEC:-20}"
frame_cmp_timeout_sec="${FRAME_COMPARE_TIMEOUT_SEC:-30}"
frame_cmp_max_points="${FRAME_COMPARE_MAX_POINTS:-15000}"
frame_cmp_plane="${FRAME_COMPARE_PLANE:-xz}"
frame_cmp_z_align="${FRAME_COMPARE_Z_ALIGN:-median}"
method_filter_raw="${METHOD_FILTER:-}"
frame_cmp_script="/home/ouc/catkin_ws/src/chapter10_tutorials/scripts/capture_wave_frame_comparison.py"
fit_only_mode="${FIT_ONLY_MODE:-true}"
sig_enable="${SIG_ENABLE:-false}"
zc_enable="${ZC_ENABLE:-false}"
gen_enable="${GEN_ENABLE:-false}"
enable_eval_node="${ENABLE_EVAL_NODE:-false}"
enable_csv_logger="${ENABLE_CSV_LOGGER:-false}"
enable_eval_plots="${ENABLE_EVAL_PLOTS:-false}"
udp_enable="${UDP_ENABLE:-false}"

common_require_int "run_sec" "$run_sec"
common_require_int "BAG_START_SEC" "$bag_start_sec"
for v in "$frame_cmp_delay_sec" "$frame_cmp_timeout_sec" "$frame_cmp_max_points"; do
  if ! [[ "$v" =~ ^[0-9]+$ ]]; then
    echo "FRAME_COMPARE_* value must be integer, got: $v" >&2
    exit 2
  fi
done
if [[ "$frame_cmp_z_align" != "none" && "$frame_cmp_z_align" != "median" && "$frame_cmp_z_align" != "mean" ]]; then
  echo "FRAME_COMPARE_Z_ALIGN must be one of: none|median|mean, got: $frame_cmp_z_align" >&2
  exit 2
fi
if [[ ! -f "$bag_file" ]]; then
  echo "bag file not found: $bag_file" >&2
  exit 3
fi

python_bin="/home/ouc/catkin_ws/.venv/bin/python3"
if [[ ! -x "$python_bin" ]]; then
  echo "python3 not found in venv: $python_bin" >&2
  exit 4
fi
if [[ ! -f "$frame_cmp_script" ]]; then
  echo "frame compare script not found: $frame_cmp_script" >&2
  exit 4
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
  exit 5
fi

method_pairs=(
  "fft:fft"
  "grid:grid"
  "mls:mls"
  "neural_cuda:neural"
  "poisson:poisson"
  "spec_ls:spec_ls"
)

case_id="livox_split_1"
case_label="Medium Sea State"

run_tag="$(date +%Y%m%d_%H%M%S)"
out_dir="/home/ouc/catkin_ws/wave_eval/fit_cmp_livox_bag_cuda_${run_tag}"
case_dir="$out_dir/$case_id"
plot_script="/home/ouc/catkin_ws/src/chapter10_tutorials/scripts/plot_fit_recon_method_results.py"
mkdir -p "$case_dir"

summary_csv="$out_dir/fit_speed_summary_all.csv"
echo "case_id,case_label,method,run_sec,err_rows,rmse_mean,mae_mean,med_mean,time_rows,analyze_ms_mean,total_ms_mean,total_fps_mean,frame_cmp_png,frame_cmp_html,frame_cmp_log,launch_log,bag_log,err_csv,timing_csv" > "$summary_csv"

echo "output_dir=$out_dir"
echo "summary=$summary_csv"
echo "bag_file=$bag_file"
echo "frame_cmp_enable=$frame_cmp_enable"
echo "frame_cmp_save_png=$frame_cmp_save_png"
echo "frame_cmp_plane=$frame_cmp_plane"
echo "frame_cmp_z_align=$frame_cmp_z_align"
echo "method_filter=${method_filter_raw:-ALL}"

method_enabled() {
  local method_label="$1"
  if [[ -z "$method_filter_raw" ]]; then
    return 0
  fi
  IFS=',' read -r -a method_filter_items <<< "$method_filter_raw"
  for item in "${method_filter_items[@]}"; do
    item="$(echo "$item" | tr '[:upper:]' '[:lower:]' | xargs)"
    if [[ -n "$item" && "$item" == "$method_label" ]]; then
      return 0
    fi
  done
  return 1
}

auto_collect_sec="$run_sec"
if (( auto_collect_sec > 5 )); then
  auto_collect_sec=$((auto_collect_sec - 5))
fi
if (( auto_collect_sec < 1 )); then
  auto_collect_sec=1
fi

emit_plots() {
  "$python_bin" "$plot_script" --summary-csv "$summary_csv" --output-dir "$out_dir" --case-id "$case_id"
}

run_one_method() {
  local method_label="$1"
  local launch_method="$2"
  local method_idx="$3"

  local prefix="${case_id}_${method_label}_${run_tag}"
  local launch_log="$case_dir/${prefix}.launch.log"
  local roscore_log="$case_dir/${prefix}.roscore.log"
  local bag_log="$case_dir/${prefix}.bag.log"
  local frame_cmp_png="$case_dir/${prefix}_frame_compare.png"
  local frame_cmp_html="$case_dir/${prefix}_frame_compare_interactive.html"
  local frame_cmp_log="$case_dir/${prefix}_frame_compare.log"
  local err_csv="$case_dir/${prefix}_reconstruction_error.csv"
  local timing_csv="$case_dir/${prefix}_timing.csv"

  local ros_port=$((13200 + method_idx))
  local master_uri="http://127.0.0.1:${ros_port}"

  local launch_pid=""
  local bag_pid=""
  local err_pid=""
  local timing_pid=""

  cleanup_local() {
    common_kill_pids "$err_pid" "$timing_pid" "$bag_pid" "$launch_pid"
    common_kill_ros_nodes "$master_uri" /livox_wave_processor /rosout
    common_kill_pids "$roscore_pid"
  }

  echo "--- START method=$method_label launch=$launch_method run_sec=$run_sec port=$ros_port ---"

  roscore -p "$ros_port" > "$roscore_log" 2>&1 &
  local roscore_pid=$!

  local master_ok
  master_ok="$(common_wait_master_ready "$master_uri" 45)"
  if [[ "$master_ok" != "1" ]]; then
    echo "${case_id},${case_label},${method_label},${run_sec},0,nan,nan,nan,0,nan,nan,nan,${frame_cmp_png},${frame_cmp_html},${frame_cmp_log},${launch_log},${bag_log},${err_csv},${timing_csv}" >> "$summary_csv"
    echo "[WARN] master not ready method=$method_label port=$ros_port"
    cleanup_local
    return 0
  fi

  timeout --signal=TERM "$((run_sec + 120))s" \
    env ROS_MASTER_URI="$master_uri" ROS_HOSTNAME=127.0.0.1 \
    roslaunch chapter10_tutorials wave_reconstruction_eval.launch \
    method:="$launch_method" reconstruction_method:="$launch_method" fit_only_mode:="$fit_only_mode" \
    sig_enable:="$sig_enable" zc_enable:="$zc_enable" \
    enable_eval_node:="$enable_eval_node" enable_csv_logger:="$enable_csv_logger" enable_eval_plots:="$enable_eval_plots" \
    udp_enable:="$udp_enable" gen_enable:="$gen_enable" \
    > "$launch_log" 2>&1 &
  launch_pid=$!

  local err_ready=0
  local time_ready=0
  for _ in $(seq 1 90); do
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
  echo "topics_ready method=$method_label err=$err_ready timing=$time_ready"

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

  local bag_args=("play" "$bag_file" "--quiet" "-r" "$bag_rate")
  if (( bag_start_sec > 0 )); then
    bag_args+=("--start" "$bag_start_sec")
  fi

  timeout --signal=TERM "${run_sec}s" \
    env ROS_MASTER_URI="$master_uri" rosbag "${bag_args[@]}" > "$bag_log" 2>&1 &
  bag_pid=$!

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
      echo "[WARN] frame compare capture failed method=$method_label"
    fi
  fi

  wait "$bag_pid" >/dev/null 2>&1 || true
  sleep 2
  if [[ -n "$err_pid" ]]; then
    wait "$err_pid" >/dev/null 2>&1 || true
  fi
  if [[ -n "$timing_pid" ]]; then
    wait "$timing_pid" >/dev/null 2>&1 || true
  fi
  if [[ -n "$launch_pid" ]]; then
    kill "$launch_pid" >/dev/null 2>&1 || true
    wait "$launch_pid" >/dev/null 2>&1 || true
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

  echo "${case_id},${case_label},${method_label},${run_sec},${err_rows},${rmse_mean},${mae_mean},${med_mean},${time_rows},${analyze_ms_mean},${total_ms_mean},${total_fps_mean},${frame_cmp_png_record},${frame_cmp_html},${frame_cmp_log},${launch_log},${bag_log},${err_csv},${timing_csv}" >> "$summary_csv"
  echo "--- DONE method=$method_label rmse_mean=$rmse_mean total_fps_mean=$total_fps_mean rows_err=$err_rows rows_time=$time_rows frame_cmp_html=$frame_cmp_html ---"

  cleanup_local
}

method_idx=0
for pair in "${method_pairs[@]}"; do
  IFS=':' read -r method_label launch_method <<< "$pair"
  if ! method_enabled "$method_label"; then
    method_idx=$((method_idx + 1))
    continue
  fi
  run_one_method "$method_label" "$launch_method" "$method_idx"
  method_idx=$((method_idx + 1))
  sleep 1
done

emit_plots

echo "All methods finished."
echo "summary=$summary_csv"
echo "plots_dir=$out_dir"
