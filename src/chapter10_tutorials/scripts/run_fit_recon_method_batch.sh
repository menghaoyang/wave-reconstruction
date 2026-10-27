#!/usr/bin/env bash
set -euo pipefail

source /home/ouc/catkin_ws/devel/setup.bash
source /home/ouc/catkin_ws/src/chapter10_tutorials/scripts/common_launch_runner.sh

run_sec="${1:-600}"
common_require_int "run_sec" "$run_sec"

fit_only_mode="${FIT_ONLY_MODE:-true}"
sig_enable="${SIG_ENABLE:-false}"
zc_enable="${ZC_ENABLE:-false}"
gen_enable="${GEN_ENABLE:-true}"
enable_eval_node="${ENABLE_EVAL_NODE:-false}"
enable_csv_logger="${ENABLE_CSV_LOGGER:-false}"
enable_eval_plots="${ENABLE_EVAL_PLOTS:-false}"
udp_enable="${UDP_ENABLE:-false}"

methods=(fft grid mls neural poisson spec_ls)
cases=(
  "low|Low Sea State|220.0|220.0|[[0.10,47.0,5.5,-6.0,0.0],[0.08,39.0,5.0,8.0,0.0],[0.07,30.0,4.4,3.0,0.0],[0.06,58.0,6.1,-12.0,0.0],[0.05,70.0,6.7,10.0,0.0]]"
  "mid|Medium Sea State|220.0|220.0|[[0.18,100.0,8.0,18.0,0.0],[0.15,81.0,7.2,25.0,0.0],[0.13,125.0,9.0,12.0,0.0],[0.11,156.0,10.0,30.0,0.0],[0.10,64.0,6.4,5.0,0.0],[0.09,196.0,11.2,22.0,0.0]]"
  "high|High Sea State|260.0|260.0|[[0.28,156.0,10.0,-28.0,0.0],[0.24,125.0,9.0,-35.0,0.0],[0.22,196.0,11.2,-20.0,0.0],[0.18,225.0,12.0,-40.0,0.0],[0.16,100.0,8.0,-15.0,0.0],[0.14,64.0,6.4,-5.0,0.0]]"
)

run_tag="$(date +%Y%m%d_%H%M%S)"
out_dir="/home/ouc/catkin_ws/wave_eval/fit_cmp_${run_tag}"
plot_script="/home/ouc/catkin_ws/src/chapter10_tutorials/scripts/plot_fit_recon_method_results.py"
python_bin="/home/ouc/catkin_ws/.venv/bin/python3"
if [[ ! -x "$python_bin" ]]; then
  python_bin="$(command -v python3 || true)"
fi
if [[ -z "$python_bin" ]]; then
  echo "python3 not found, cannot generate plots" >&2
  exit 3
fi

mkdir -p "$out_dir"
summary_csv="$out_dir/fit_speed_summary_all.csv"
echo "case_id,case_label,method,run_sec,err_rows,rmse_mean,mae_mean,med_mean,time_rows,analyze_ms_mean,total_ms_mean,total_fps_mean,launch_log,err_csv,timing_csv" > "$summary_csv"

echo "output_dir=$out_dir"
echo "summary=$summary_csv"

emit_plots() {
  local case_id="${1:-}"
  if [[ -n "$case_id" ]]; then
    "$python_bin" "$plot_script" --summary-csv "$summary_csv" --output-dir "$out_dir" --case-id "$case_id"
  else
    "$python_bin" "$plot_script" --summary-csv "$summary_csv" --output-dir "$out_dir"
  fi
}

collect_sec="$run_sec"
if (( collect_sec > 5 )); then
  collect_sec=$((collect_sec - 5))
fi
if (( collect_sec < 1 )); then
  collect_sec=1
fi

run_one_method_parallel() {
  local case_id="$1"
  local case_label="$2"
  local method="$3"
  local case_dir="$4"
  local gen_len="$5"
  local proc_x="$6"
  local components="$7"
  local base_port="$8"
  local method_idx="$9"

  local prefix="${case_id}_${method}_${run_tag}"
  local launch_log="$case_dir/${prefix}.launch.log"
  local roscore_log="$case_dir/${prefix}.roscore.log"
  local err_csv="$case_dir/${prefix}_reconstruction_error.csv"
  local timing_csv="$case_dir/${prefix}_timing.csv"
  local row_csv="$case_dir/${prefix}_summary_row.csv"

  local ros_port=$((base_port + method_idx))
  local master_uri="http://127.0.0.1:${ros_port}"

  (
    set +e

    roscore -p "$ros_port" > "$roscore_log" 2>&1 &
    local roscore_pid=$!
    local launch_pid=""
    local err_pid=""
    local timing_pid=""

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
      kill "$roscore_pid" >/dev/null 2>&1 || true
      wait "$roscore_pid" >/dev/null 2>&1 || true
    }
    trap cleanup_local EXIT

    local master_ok
    master_ok="$(common_wait_master_ready "$master_uri" 45)"
    if [[ "$master_ok" != "1" ]]; then
      echo "${case_id},${case_label},${method},${run_sec},0,nan,nan,nan,0,nan,nan,nan,${launch_log},${err_csv},${timing_csv}" > "$row_csv"
      echo "[WARN] master not ready case=$case_id method=$method port=$ros_port"
      exit 0
    fi

    timeout --signal=TERM "${run_sec}s" \
      env ROS_MASTER_URI="$master_uri" ROS_HOSTNAME=127.0.0.1 \
      roslaunch chapter10_tutorials wave_reconstruction_eval.launch \
      method:="$method" reconstruction_method:="$method" fit_only_mode:="$fit_only_mode" \
      sig_enable:="$sig_enable" zc_enable:="$zc_enable" gen_enable:="$gen_enable" \
      enable_eval_node:="$enable_eval_node" enable_csv_logger:="$enable_csv_logger" enable_eval_plots:="$enable_eval_plots" \
      udp_enable:="$udp_enable" \
      gen_use_components_arg:=true gen_components:="$components" \
      gen_length_x:="$gen_len" proc_x_max:="$proc_x" \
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
    echo "topics_ready case=$case_id method=$method err=$err_ready timing=$time_ready port=$ros_port"

    if [[ "$err_ready" == "1" ]]; then
      timeout --signal=TERM "${collect_sec}s" \
        env ROS_MASTER_URI="$master_uri" rostopic echo -p /wave/reconstruction_error > "$err_csv" 2>/dev/null &
      err_pid=$!
    fi
    if [[ "$time_ready" == "1" ]]; then
      timeout --signal=TERM "${collect_sec}s" \
        env ROS_MASTER_URI="$master_uri" rostopic echo -p /wave/reconstruction_timing > "$timing_csv" 2>/dev/null &
      timing_pid=$!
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

    echo "${case_id},${case_label},${method},${run_sec},${err_rows},${rmse_mean},${mae_mean},${med_mean},${time_rows},${analyze_ms_mean},${total_ms_mean},${total_fps_mean},${launch_log},${err_csv},${timing_csv}" > "$row_csv"
    echo "--- DONE case=$case_id method=$method rmse_mean=$rmse_mean total_ms_mean=$total_ms_mean total_fps_mean=$total_fps_mean ---"
  ) &
}

for c in "${cases[@]}"; do
  IFS='|' read -r case_id case_label gen_len proc_x components <<< "$c"
  case_dir="$out_dir/$case_id"
  mkdir -p "$case_dir"

  echo "=== START case=$case_id label=$case_label run_sec=$run_sec ==="
  echo "case_dir=$case_dir"

  base_port=$((12000 + RANDOM % 1000))
  idx=0
  for method in "${methods[@]}"; do
    echo "--- START case=$case_id method=$method run_sec=$run_sec (serial) ---"
    run_one_method_parallel "$case_id" "$case_label" "$method" "$case_dir" "$gen_len" "$proc_x" "$components" "$base_port" "$idx"
    pid="$!"
    wait "$pid" || true

    row_csv="$case_dir/${case_id}_${method}_${run_tag}_summary_row.csv"
    if [[ -f "$row_csv" ]]; then
      cat "$row_csv" >> "$summary_csv"
    else
      echo "${case_id},${case_label},${method},${run_sec},0,nan,nan,nan,0,nan,nan,nan,,,," >> "$summary_csv"
      echo "[WARN] missing row file case=$case_id method=$method"
    fi

    idx=$((idx + 1))
    sleep 1
  done

  emit_plots "$case_id"
  echo "=== CASE DONE case=$case_id label=$case_label ==="
done

emit_plots
echo "All cases finished."
echo "summary=$summary_csv"
echo "plots_dir=$out_dir"
