#!/usr/bin/env bash
set -euo pipefail

source /home/ouc/catkin_ws/.venv/bin/activate
source /home/ouc/catkin_ws/devel/setup.bash
source /home/ouc/catkin_ws/src/chapter10_tutorials/scripts/common_launch_runner.sh

run_sec="${1:-180}"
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

base_out="/home/ouc/catkin_ws/wave_eval/four_sea_sig_compare_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$base_out"
summary_csv="$base_out/summary.csv"

echo "case_id,case_label,run_sec,old_sig_rows,old_sig_h_mean,old_sig_h_rmse,old_sig_h_med,old_sig_pass_rate,local_sig_rows,local_sig_h_mean,local_sig_h_rmse,local_sig_h_med,local_sig_pass_rate,zc_rows,zc_h_mean,zc_h_rmse,zc_h_med,zc_pass_rate,run_dir" > "$summary_csv"

cases=(
  "low|Low Sea State|[[0.10,47.0,5.5,-6.0,0.0],[0.08,39.0,5.0,8.0,0.0],[0.07,30.0,4.4,3.0,0.0],[0.06,58.0,6.1,-12.0,0.0],[0.05,70.0,6.7,10.0,0.0]]"
  "mid|Medium Sea State|[[0.18,100.0,8.0,18.0,0.0],[0.15,81.0,7.2,25.0,0.0],[0.13,125.0,9.0,12.0,0.0],[0.11,156.0,10.0,30.0,0.0],[0.10,64.0,6.4,5.0,0.0],[0.09,196.0,11.2,22.0,0.0]]"
  "high|High Sea State|[[0.28,156.0,10.0,-28.0,0.0],[0.24,125.0,9.0,-35.0,0.0],[0.22,196.0,11.2,-20.0,0.0],[0.18,225.0,12.0,-40.0,0.0],[0.16,100.0,8.0,-15.0,0.0],[0.14,64.0,6.4,-5.0,0.0]]"
  "severe|Severe Sea State|[[0.36,196.0,11.8,-35.0,0.0],[0.32,256.0,13.5,-48.0,0.0],[0.28,156.0,10.5,-22.0,0.0],[0.24,125.0,9.2,-30.0,0.0],[0.20,100.0,8.0,-12.0,0.0],[0.18,81.0,7.3,-8.0,0.0]]"
)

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

idx=0
for c in "${cases[@]}"; do
  IFS='|' read -r case_id case_label components <<< "$c"

  case_dir="$base_out/$case_id"
  old_dir="$case_dir/old_sig"
  local_dir="$case_dir/local_sig"
  zc_dir="$case_dir/zc"
  mkdir -p "$old_dir" "$local_dir" "$zc_dir"

  prefix_old="${case_id}_${run_tag}_old_sig"
  prefix_local="${case_id}_${run_tag}_local_sig"
  prefix_zc="${case_id}_${run_tag}_zc_hm0"
  gen_log="$case_dir/${case_id}_${run_tag}.gen.log"
  recon_log="$case_dir/${case_id}_${run_tag}.recon.log"
  roscore_log="$case_dir/${case_id}_${run_tag}.roscore.log"
  eval_old_log="$old_dir/${prefix_old}.eval.log"
  eval_local_log="$local_dir/${prefix_local}.eval.log"
  eval_zc_log="$zc_dir/${prefix_zc}.eval.log"

  stats_old_csv="$old_dir/${prefix_old}_stats.csv"
  stats_local_csv="$local_dir/${prefix_local}_stats.csv"
  stats_zc_csv="$zc_dir/${prefix_zc}_stats.csv"

  ros_port=$((15120 + idx))
  uri="http://127.0.0.1:${ros_port}"

  echo "=== CASE ${case_id} (${case_label}) START ==="
  echo "output: $case_dir"

  roscore -p "$ros_port" > "$roscore_log" 2>&1 &
  roscore_pid=$!

  if [[ "$(common_wait_master_ready "$uri" 45)" != "1" ]]; then
    echo "[WARN] roscore not ready: $uri"
    cleanup_case "$uri" "$roscore_pid"
    echo "${case_id},${case_label},${run_sec},0,nan,nan,nan,nan,0,nan,nan,nan,nan,0,nan,nan,nan,nan,${case_dir}" >> "$summary_csv"
    idx=$((idx + 1))
    continue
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

  echo "${case_id},${case_label},${run_sec},${old_rows},${old_mean},${old_rmse},${old_med},${old_pass},${local_rows},${local_mean},${local_rmse},${local_med},${local_pass},${zc_rows},${zc_mean},${zc_rmse},${zc_med},${zc_pass},${case_dir}" >> "$summary_csv"

  echo "=== CASE ${case_id} DONE: old_rmse=${old_rmse}, local_rmse=${local_rmse}, zc_rmse=${zc_rmse} ==="
  idx=$((idx + 1))
done

echo "All cases done."
echo "summary: $summary_csv"
echo "output_dir: $base_out"