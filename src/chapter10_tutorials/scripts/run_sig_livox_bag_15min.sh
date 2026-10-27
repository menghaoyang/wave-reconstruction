#!/usr/bin/env bash
set -euo pipefail

source /home/ouc/catkin_ws/.venv/bin/activate
source /home/ouc/catkin_ws/devel/setup.bash
source /home/ouc/catkin_ws/src/chapter10_tutorials/scripts/common_launch_runner.sh
export PATH="/home/ouc/catkin_ws/.venv/bin:$PATH"

run_sec="${1:-900}"
bag_file="${2:-/home/ouc/catkin_ws/livox_split_1.bag}"
bag_rate="${BAG_RATE:-1.0}"
bag_start_sec="${BAG_START_SEC:-0}"
ros_port="${ROS_PORT:-14100}"
proc_x_min="${PROC_X_MIN:-0.0}"
proc_x_max="${PROC_X_MAX:-220.0}"
method="${METHOD:-fft}"
reconstruction_method="${RECONSTRUCTION_METHOD:-$method}"
sig_enable="${SIG_ENABLE:-true}"
zc_enable="${ZC_ENABLE:-false}"
gen_enable="${GEN_ENABLE:-false}"
csv_prefix_override="${CSV_PREFIX:-}"

common_require_int "run_sec" "$run_sec"
common_require_int "BAG_START_SEC" "$bag_start_sec"
common_require_int "ROS_PORT" "$ros_port"
if [[ ! -f "$bag_file" ]]; then
  echo "bag file not found: $bag_file" >&2
  exit 3
fi

python_bin="/home/ouc/catkin_ws/.venv/bin/python3"
if [[ ! -x "$python_bin" ]]; then
  echo "python3 not found in venv: $python_bin" >&2
  exit 4
fi

run_tag="$(date +%Y%m%d_%H%M%S)"
out_dir="/home/ouc/catkin_ws/wave_eval/sig_cmp_livox_bag_${run_tag}"
case_id="livox_split_1"
case_label="livox_split_1_bag"
case_dir="$out_dir/$case_id"

mkdir -p "$case_dir"

summary_csv="$out_dir/sig_summary.csv"
echo "case_id,case_label,run_sec,sig_rows,hs_mean,hs_std,hs_med,a_mean,tide_mean,n_points_mean,plot_png,sig_csv,timing_csv,stats_csv,samples_csv,context_txt,launch_log,bag_log,roscore_log" > "$summary_csv"

log_file="/tmp/run_sig_livox_bag_${run_tag}.log"
echo "$log_file" > /tmp/run_sig_livox_bag_current.logpath
ln -sfn "$log_file" "$out_dir/run_live.log"

prefix_default="${case_id}_sig_${run_tag}"
prefix="${csv_prefix_override:-$prefix_default}"
launch_log="$case_dir/${prefix}.launch.log"
bag_log="$case_dir/${prefix}.bag.log"
roscore_log="$case_dir/${prefix}.roscore.log"
sig_csv="$case_dir/${prefix}_sig_params.csv"
timing_csv="$case_dir/${prefix}_timing.csv"
stats_csv="$case_dir/${prefix}_stats.csv"
samples_csv="$case_dir/${prefix}_samples.csv"
plot_png="$case_dir/${prefix}_summary.png"
context_txt="$case_dir/${prefix}_context.txt"

{
  echo "output_dir=$out_dir"
  echo "summary=$summary_csv"
  echo "log_file=$log_file"
  echo "bag_file=$bag_file"
  echo "run_sec=$run_sec"

  cat > "$context_txt" <<CTX
# Wave Evaluation Context
generated_at_local=$(date "+%Y-%m-%d %H:%M:%S")
output_dir=$case_dir

[input]
source=rosbag
topic=/livox/lidar
bag_file=$bag_file
bag_rate=$bag_rate
bag_start_sec=$bag_start_sec
run_sec=$run_sec

[reconstruction]
eval_mode=sig
est_topic=/wave/params_sig
method=fft
reconstruction_method=fft
sig_enable=true
zc_enable=false
gen_enable=false
fit_only_mode=false
proc_x_min=$proc_x_min
proc_x_max=$proc_x_max

[notes]
bag has no generator-truth topics (/wave/params_gen,/wave/summary_gen),
so this run reports SIG output stability statistics from /wave/params_sig.
CTX

  master_uri="http://127.0.0.1:${ros_port}"

  roscore -p "$ros_port" > "$roscore_log" 2>&1 &
  roscore_pid=$!
  launch_pid=""
  bag_pid=""
  sig_pid=""
  timing_pid=""

  cleanup_all() {
    if [[ -n "$sig_pid" ]]; then
      kill "$sig_pid" >/dev/null 2>&1 || true
      wait "$sig_pid" >/dev/null 2>&1 || true
    fi
    if [[ -n "$timing_pid" ]]; then
      kill "$timing_pid" >/dev/null 2>&1 || true
      wait "$timing_pid" >/dev/null 2>&1 || true
    fi
    if [[ -n "$bag_pid" ]]; then
      kill "$bag_pid" >/dev/null 2>&1 || true
      wait "$bag_pid" >/dev/null 2>&1 || true
    fi
    if [[ -n "$launch_pid" ]]; then
      kill "$launch_pid" >/dev/null 2>&1 || true
      wait "$launch_pid" >/dev/null 2>&1 || true
    fi
    env ROS_MASTER_URI="$master_uri" rosnode kill /wave_reconstruction_csv_logger /wave_reconstruction_eval /livox_wave_processor /rosout >/dev/null 2>&1 || true
    kill "$roscore_pid" >/dev/null 2>&1 || true
    wait "$roscore_pid" >/dev/null 2>&1 || true
  }
  trap cleanup_all EXIT

  master_ok="$(common_wait_master_ready "$master_uri" 45)"

  if [[ "$master_ok" != "1" ]]; then
    echo "[ERROR] roscore not ready"
    echo "${case_id},${case_label},${run_sec},0,nan,nan,nan,nan,nan,nan,${plot_png},${sig_csv},${timing_csv},${stats_csv},${samples_csv},${context_txt},${launch_log},${bag_log},${roscore_log}" >> "$summary_csv"
    exit 1
  fi

  timeout --signal=TERM "$((run_sec + 120))s" \
    env ROS_MASTER_URI="$master_uri" ROS_HOSTNAME=127.0.0.1 \
    roslaunch chapter10_tutorials wave_reconstruction_eval.launch \
    method:="$method" reconstruction_method:="$reconstruction_method" \
    sig_enable:="$sig_enable" zc_enable:="$zc_enable" \
    eval_mode:=sig est_topic:=/wave/params_sig \
    eval_sig_truth_mode:=spectral \
    eval_sig_est_height_mode:=index \
    eval_sig_est_height_index:=0 \
    enable_eval_node:=true enable_csv_logger:=true enable_eval_plots:=true \
    eval_plot_layout:=sig_attachment_hs_pct \
    eval_plot_show_gen_h13_truth:=false \
    eval_plot_show_recon_hm0:=false \
    eval_plot_period_compare_enable:=false \
    csv_output_dir:="$case_dir" csv_use_timestamp_dir:=false csv_prefix:="$prefix" \
    gen_enable:="$gen_enable" \
    proc_x_min:="$proc_x_min" proc_x_max:="$proc_x_max" \
    > "$launch_log" 2>&1 &
  launch_pid=$!

  topic_ok=0
  for _ in $(seq 1 90); do
    if env ROS_MASTER_URI="$master_uri" rostopic info /wave/params_sig >/dev/null 2>&1; then
      topic_ok=1
      break
    fi
    sleep 1
  done
  echo "params_sig_ready=$topic_ok"

  timeout --signal=TERM "${run_sec}s" \
    env ROS_MASTER_URI="$master_uri" rostopic echo -p /wave/params_sig > "$sig_csv" 2>/dev/null &
  sig_pid=$!

  timeout --signal=TERM "${run_sec}s" \
    env ROS_MASTER_URI="$master_uri" rostopic echo -p /wave/reconstruction_timing > "$timing_csv" 2>/dev/null &
  timing_pid=$!

  bag_args=(play "$bag_file" --quiet -r "$bag_rate")
  if (( bag_start_sec > 0 )); then
    bag_args+=(--start "$bag_start_sec")
  fi

  timeout --signal=TERM "${run_sec}s" env ROS_MASTER_URI="$master_uri" rosbag "${bag_args[@]}" > "$bag_log" 2>&1 &
  bag_pid=$!

  wait "$bag_pid" >/dev/null 2>&1 || true
  wait "$sig_pid" >/dev/null 2>&1 || true
  wait "$timing_pid" >/dev/null 2>&1 || true

  kill "$launch_pid" >/dev/null 2>&1 || true
  wait "$launch_pid" >/dev/null 2>&1 || true
  launch_pid=""

    read sig_rows hs_mean hs_std hs_med a_mean tide_mean n_points_mean <<<"$($python_bin - "$sig_csv" <<'PY'
  import csv
  import math
  import statistics
  import sys

  path = sys.argv[1]
  hs = []
  a = []
  tide = []
  npts = []

  try:
    with open(path, "r", newline="") as f:
      reader = csv.reader(f)
      header = next(reader, None)
      for row in reader:
        # rostopic -p may emit comma-containing labels, so parse from row tail.
        if len(row) < 4:
          continue
        try:
          hs_v = float(row[-4])
          a_v = float(row[-3])
          tide_v = float(row[-2])
          n_v = float(row[-1])
        except Exception:
          continue
        if math.isfinite(hs_v):
          hs.append(hs_v)
        if math.isfinite(a_v):
          a.append(a_v)
        if math.isfinite(tide_v):
          tide.append(tide_v)
        if math.isfinite(n_v):
          npts.append(n_v)
  except FileNotFoundError:
    pass

def mean(v):
    return sum(v) / len(v) if v else float("nan")

def med(v):
    return statistics.median(v) if v else float("nan")

def std(v):
    return statistics.pstdev(v) if v else float("nan")

def fmt(v):
    if not math.isfinite(v):
        return "nan"
    return f"{v:.6f}"

print(
    f"{len(hs)} {fmt(mean(hs))} {fmt(std(hs))} {fmt(med(hs))} {fmt(mean(a))} {fmt(mean(tide))} {fmt(mean(npts))}"
)
PY
)"

  echo "${case_id},${case_label},${run_sec},${sig_rows},${hs_mean},${hs_std},${hs_med},${a_mean},${tide_mean},${n_points_mean},${plot_png},${sig_csv},${timing_csv},${stats_csv},${samples_csv},${context_txt},${launch_log},${bag_log},${roscore_log}" >> "$summary_csv"

  echo "DONE"
  echo "sig_rows=$sig_rows hs_mean=$hs_mean hs_std=$hs_std hs_med=$hs_med"
  echo "summary=$summary_csv"
  echo "output_dir=$out_dir"
} > "$log_file" 2>&1

echo "run_started_log=$log_file"
echo "summary=$summary_csv"
echo "output_dir=$out_dir"
