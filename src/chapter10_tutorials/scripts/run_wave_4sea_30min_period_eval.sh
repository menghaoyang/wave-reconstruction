#!/usr/bin/env bash
set -euo pipefail

source /home/ouc/catkin_ws/.venv/bin/activate
source /home/ouc/catkin_ws/devel/setup.bash
source /home/ouc/catkin_ws/src/chapter10_tutorials/scripts/common_launch_runner.sh

run_sec="${1:-1200}"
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

recon_launch_args=("${@:3}")

base_out="/home/ouc/catkin_ws/wave_eval/four_sea_states_period_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$base_out"
summary_csv="$base_out/summary.csv"
latest_dir="/home/ouc/catkin_ws/wave_eval/four_sea_states_latest"
mkdir -p "$latest_dir"

echo "case_id,case_label,run_sec,stats_rows,h_mean,h_rmse,h_med,t_mean,t_rmse,t_med,pass_rate,plot_png,stats_csv,samples_csv,gen_log,recon_log,eval_log,roscore_log" > "$summary_csv"
echo "run_id=$(basename "$base_out")" > "$latest_dir/latest_run.txt"
echo "run_sec=$run_sec" >> "$latest_dir/latest_run.txt"
echo "rviz_enable=$rviz_enable" >> "$latest_dir/latest_run.txt"

cases=(
  "low|Low Sea State|[[0.10,47.0,5.5,-6.0,0.0],[0.08,39.0,5.0,8.0,0.0],[0.07,30.0,4.4,3.0,0.0],[0.06,58.0,6.1,-12.0,0.0],[0.05,70.0,6.7,10.0,0.0]]"
  "mid|Medium Sea State|[[0.18,100.0,8.0,18.0,0.0],[0.15,81.0,7.2,25.0,0.0],[0.13,125.0,9.0,12.0,0.0],[0.11,156.0,10.0,30.0,0.0],[0.10,64.0,6.4,5.0,0.0],[0.09,196.0,11.2,22.0,0.0]]"
  "high|High Sea State|[[0.28,156.0,10.0,-28.0,0.0],[0.24,125.0,9.0,-35.0,0.0],[0.22,196.0,11.2,-20.0,0.0],[0.18,225.0,12.0,-40.0,0.0],[0.16,100.0,8.0,-15.0,0.0],[0.14,64.0,6.4,-5.0,0.0]]"
  "severe|Severe Sea State|[[0.36,196.0,11.8,-35.0,0.0],[0.32,256.0,13.5,-48.0,0.0],[0.28,156.0,10.5,-22.0,0.0],[0.24,125.0,9.2,-30.0,0.0],[0.20,100.0,8.0,-12.0,0.0],[0.18,81.0,7.3,-8.0,0.0]]"
)

cleanup_case() {
  local uri="$1"
  local roscore_pid="$2"
  local gen_pid="$3"
  local recon_pid="$4"
  local eval_pid="$5"

  common_kill_pids "$eval_pid" "$recon_pid" "$gen_pid"
  common_kill_ros_nodes "$uri" /period/wave_reconstruction_eval /period/wave_reconstruction_csv_logger /livox_wave_processor /wave_irregular_publisher
  common_kill_pids "$roscore_pid"
}

parse_last_stats() {
  local stats_file="$1"
  if [[ -f "$stats_file" ]]; then
    awk -F',' 'NR>1{last=$0} END{if(last!=""){split(last,a,","); printf "%s %s %s %s %s %s %s", (NR-1), a[5], a[6], a[7], a[8], a[9], a[10]} else {printf "0 nan nan nan nan nan nan"}}' "$stats_file"
  else
    printf "0 nan nan nan nan nan nan"
  fi
}

idx=0
for c in "${cases[@]}"; do
  IFS='|' read -r case_id case_label components <<< "$c"

  case_dir="$base_out/$case_id"
  mkdir -p "$case_dir"

  prefix="${case_id}_${run_tag}_period"
  gen_log="$case_dir/${case_id}_${run_tag}.gen.log"
  recon_log="$case_dir/${case_id}_${run_tag}.recon.log"
  eval_log="$case_dir/${prefix}.eval.log"
  roscore_log="$case_dir/${case_id}_${run_tag}.roscore.log"
  stats_csv="$case_dir/${prefix}_stats.csv"
  samples_csv="$case_dir/${prefix}_samples.csv"
  plot_png="$case_dir/${prefix}_summary.png"

  ros_port=$((15040 + idx))
  uri="http://127.0.0.1:${ros_port}"

  echo "=== CASE ${case_id} (${case_label}) START ==="
  echo "output: $case_dir"
  if (( ${#recon_launch_args[@]} > 0 )); then
    echo "recon args: ${recon_launch_args[*]}"
  fi

  roscore -p "$ros_port" > "$roscore_log" 2>&1 &
  roscore_pid=$!

  if [[ "$(common_wait_master_ready "$uri" 45)" != "1" ]]; then
    echo "[WARN] roscore not ready: $uri"
    cleanup_case "$uri" "$roscore_pid" "" "" ""
    echo "${case_id},${case_label},${run_sec},0,nan,nan,nan,nan,nan,nan,nan,${plot_png},${stats_csv},${samples_csv},${gen_log},${recon_log},${eval_log},${roscore_log}" >> "$summary_csv"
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
    "${recon_launch_args[@]}" \
    > "$recon_log" 2>&1 &
  recon_pid=$!

  env ROS_MASTER_URI="$uri" ROS_HOSTNAME=127.0.0.1 \
    roslaunch chapter10_tutorials wave_reconstruction_eval.launch \
    eval_ns:=period \
    csv_output_dir:="$case_dir" \
    csv_prefix:="$prefix" \
    eval_mode:=sig \
    est_topic:=/wave/params_zc \
    eval_sig_truth_mode:=h13 \
    eval_sig_est_height_mode:=h13 \
    eval_sig_est_height_index:=0 \
    eval_sig_period_index:=1 \
    eval_period_compare_enable:=true \
    eval_error_topic:=/wave/params_error_period \
    eval_stats_topic:=/wave/params_error_stats_period \
    eval_plot_layout:=sig_attachment \
    eval_plot_period_compare_enable:=true \
    eval_plot_recon_h13_topic:=/wave/params_zc \
    eval_plot_recon_h13_index:=0 \
    eval_plot_recon_hm0_topic:=/wave/params_zc \
    eval_plot_recon_hm0_index:=2 \
    eval_plot_recon_period_topic:=/wave/params_zc \
    eval_plot_recon_period_index:=1 \
    eval_plot_recon_tp_zc_topic:=/wave/params_zc \
    eval_plot_recon_tp_zc_index:=1 \
    > "$eval_log" 2>&1 &
  eval_pid=$!

  common_wait_topic_ready "$uri" "/wave/summary_gen" 120 >/dev/null || true
  common_wait_topic_ready "$uri" "/wave/params_zc" 120 >/dev/null || true

  echo "running ${run_sec}s ..."
  sleep "$run_sec"

  cleanup_case "$uri" "$roscore_pid" "$gen_pid" "$recon_pid" "$eval_pid"

  read stats_rows h_mean h_rmse h_med t_mean t_rmse t_med <<< "$(parse_last_stats "$stats_csv")"
  pass_rate="nan"
  if [[ -f "$stats_csv" ]]; then
    pass_rate="$(awk -F',' 'NR>1{last=$0} END{if(last!=""){split(last,a,","); printf "%.6f", a[11]} else {printf "nan"}}' "$stats_csv")"
  fi

  echo "${case_id},${case_label},${run_sec},${stats_rows},${h_mean},${h_rmse},${h_med},${t_mean},${t_rmse},${t_med},${pass_rate},${plot_png},${stats_csv},${samples_csv},${gen_log},${recon_log},${eval_log},${roscore_log}" >> "$summary_csv"

  if [[ -f "$plot_png" ]]; then
    cp -f "$plot_png" "$latest_dir/${case_id}_period_summary.png"
  fi
  if [[ -f "$stats_csv" ]]; then
    cp -f "$stats_csv" "$latest_dir/${case_id}_period_stats.csv"
  fi
  if [[ -f "$samples_csv" ]]; then
    cp -f "$samples_csv" "$latest_dir/${case_id}_period_samples.csv"
  fi

  echo "=== CASE ${case_id} DONE: h_rmse=${h_rmse}, t_rmse=${t_rmse} ==="
  idx=$((idx + 1))
  sleep 2
done

echo "All cases done."
echo "summary: $summary_csv"
echo "output_dir: $base_out"

cp -f "$summary_csv" "$latest_dir/summary_period.csv"
{
  echo "# latest period 4-sea-state run"
  echo "run_dir=$base_out"
  echo "summary=$summary_csv"
  echo "generated_at=$(date '+%Y-%m-%d %H:%M:%S')"
} > "$latest_dir/latest_period_run.txt"
echo "latest_dir: $latest_dir"