#!/usr/bin/env bash
set -euo pipefail

source /home/ouc/catkin_ws/.venv/bin/activate
source /home/ouc/catkin_ws/devel/setup.bash
source /home/ouc/catkin_ws/src/chapter10_tutorials/scripts/common_launch_runner.sh

run_sec="${1:-600}"
common_require_int "run_sec" "$run_sec"

if (( run_sec % 60 == 0 )); then
  run_tag="$((run_sec / 60))min"
else
  run_tag="${run_sec}s"
fi

rviz_enable="${2:-false}"
if [[ "$rviz_enable" != "true" && "$rviz_enable" != "false" ]]; then
  echo "rviz_enable must be true or false, got: ${rviz_enable}" >&2
  exit 2
fi

base_out="/home/ouc/catkin_ws/wave_eval/low_sig_compare_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$base_out"
summary_csv="$base_out/summary.csv"

components="[[0.10,47.0,5.5,-6.0,0.0],[0.08,39.0,5.0,8.0,0.0],[0.07,30.0,4.4,3.0,0.0],[0.06,58.0,6.1,-12.0,0.0],[0.05,70.0,6.7,10.0,0.0]]"

old_dir="$base_out/old_sig"
local_dir="$base_out/local_sig"
zc_dir="$base_out/zc"
mkdir -p "$old_dir" "$local_dir" "$zc_dir"

echo "run_sec,old_sig_rows,old_sig_h_mean,old_sig_h_rmse,old_sig_h_med,old_sig_pass_rate,local_sig_rows,local_sig_h_mean,local_sig_h_rmse,local_sig_h_med,local_sig_pass_rate,zc_rows,zc_h_mean,zc_h_rmse,zc_h_med,zc_pass_rate,run_dir" > "$summary_csv"

cleanup_case() {
  local uri="$1"
  local roscore_pid="$2"
  shift 2
  common_kill_pids "$@"
  common_kill_ros_nodes "$uri" /old_sig/wave_reconstruction_eval /old_sig/wave_reconstruction_csv_logger /local_sig/wave_reconstruction_eval /local_sig/wave_reconstruction_csv_logger /zc/wave_reconstruction_eval /zc/wave_reconstruction_csv_logger /livox_wave_processor /wave_irregular_publisher
  common_kill_pids "$roscore_pid"
}

parse_last_stats() {
  local stats_file="$1"
  if [[ -f "$stats_file" ]]; then
    awk -F',' 'NR>1{last=$0} END{if(last!=""){split(last,a,","); printf "%s %s %s %s %s", (NR-1), a[5], a[6], a[7], a[11]} else {printf "0 nan nan nan nan"}}' "$stats_file"
  else
    printf "0 nan nan nan nan"
  fi
}

prefix_old="low_${run_tag}_old_sig"
prefix_local="low_${run_tag}_local_sig"
prefix_zc="low_${run_tag}_zc_hm0"
gen_log="$base_out/low_${run_tag}.gen.log"
recon_log="$base_out/low_${run_tag}.recon.log"
roscore_log="$base_out/low_${run_tag}.roscore.log"
eval_old_log="$old_dir/${prefix_old}.eval.log"
eval_local_log="$local_dir/${prefix_local}.eval.log"
eval_zc_log="$zc_dir/${prefix_zc}.eval.log"
stats_old_csv="$old_dir/${prefix_old}_stats.csv"
stats_local_csv="$local_dir/${prefix_local}_stats.csv"
stats_zc_csv="$zc_dir/${prefix_zc}_stats.csv"

ros_port=15220
uri="http://127.0.0.1:${ros_port}"

roscore -p "$ros_port" > "$roscore_log" 2>&1 &
roscore_pid=$!
if [[ "$(common_wait_master_ready "$uri" 45)" != "1" ]]; then
  echo "[WARN] roscore not ready: $uri"
  cleanup_case "$uri" "$roscore_pid"
  exit 1
fi

env ROS_MASTER_URI="$uri" ROS_HOSTNAME=127.0.0.1 \
  roslaunch chapter10_tutorials wave_irregular_with_rviz.launch \
  rviz_enable:="$rviz_enable" \
  gen_components:="$components" \
  > "$gen_log" 2>&1 &
gen_pid=$!

env ROS_MASTER_URI="$uri" ROS_HOSTNAME=127.0.0.1 \
  roslaunch chapter10_tutorials wave_reconstruction.launch \
  sig_local_enable:=true \
  > "$recon_log" 2>&1 &
recon_pid=$!

env ROS_MASTER_URI="$uri" ROS_HOSTNAME=127.0.0.1 \
  roslaunch chapter10_tutorials wave_reconstruction_eval.launch \
  eval_ns:=old_sig \
  csv_output_dir:="$old_dir" \
  csv_prefix:="$prefix_old" \
  eval_mode:=sig \
  est_topic:=/wave/params_sig \
  eval_sig_truth_mode:=spectral \
  eval_error_topic:=/wave/params_error_sig_old \
  eval_stats_topic:=/wave/params_error_stats_sig_old \
  eval_plot_layout:=sig_attachment_hs_pct \
  > "$eval_old_log" 2>&1 &
eval_old_pid=$!

env ROS_MASTER_URI="$uri" ROS_HOSTNAME=127.0.0.1 \
  roslaunch chapter10_tutorials wave_reconstruction_eval.launch \
  eval_ns:=local_sig \
  csv_output_dir:="$local_dir" \
  csv_prefix:="$prefix_local" \
  eval_mode:=sig \
  est_topic:=/wave/params_sig_local \
  eval_sig_truth_mode:=spectral \
  eval_error_topic:=/wave/params_error_sig_local \
  eval_stats_topic:=/wave/params_error_stats_sig_local \
  eval_plot_layout:=sig_attachment_hs_pct \
  > "$eval_local_log" 2>&1 &
eval_local_pid=$!

env ROS_MASTER_URI="$uri" ROS_HOSTNAME=127.0.0.1 \
  roslaunch chapter10_tutorials wave_reconstruction_eval.launch \
  eval_ns:=zc \
  csv_output_dir:="$zc_dir" \
  csv_prefix:="$prefix_zc" \
  eval_mode:=sig \
  est_topic:=/wave/params_zc \
  eval_sig_truth_mode:=spectral \
  eval_sig_est_height_mode:=spectral \
  eval_error_topic:=/wave/params_error_zc_hm0 \
  eval_stats_topic:=/wave/params_error_stats_zc_hm0 \
  eval_plot_layout:=sig_attachment_hs_pct \
  > "$eval_zc_log" 2>&1 &
eval_zc_pid=$!

common_wait_topic_ready "$uri" "/wave/summary_gen" 120 >/dev/null || true
common_wait_topic_ready "$uri" "/wave/params_sig" 120 >/dev/null || true
common_wait_topic_ready "$uri" "/wave/params_sig_local" 120 >/dev/null || true
common_wait_topic_ready "$uri" "/wave/params_zc" 120 >/dev/null || true

echo "running ${run_sec}s ..."
sleep "$run_sec"

cleanup_case "$uri" "$roscore_pid" "$eval_zc_pid" "$eval_local_pid" "$eval_old_pid" "$recon_pid" "$gen_pid"

read old_rows old_mean old_rmse old_med old_pass <<< "$(parse_last_stats "$stats_old_csv")"
read local_rows local_mean local_rmse local_med local_pass <<< "$(parse_last_stats "$stats_local_csv")"
read zc_rows zc_mean zc_rmse zc_med zc_pass <<< "$(parse_last_stats "$stats_zc_csv")"

echo "${run_sec},${old_rows},${old_mean},${old_rmse},${old_med},${old_pass},${local_rows},${local_mean},${local_rmse},${local_med},${local_pass},${zc_rows},${zc_mean},${zc_rmse},${zc_med},${zc_pass},${base_out}" >> "$summary_csv"
echo "summary: $summary_csv"
echo "output_dir: $base_out"