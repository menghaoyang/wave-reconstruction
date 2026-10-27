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

base_out="/home/ouc/catkin_ws/wave_eval/four_sea_states_dual_sig_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$base_out"
summary_csv="$base_out/summary.csv"
latest_dir="/home/ouc/catkin_ws/wave_eval/four_sea_states_latest"
mkdir -p "$latest_dir"

echo "case_id,case_label,run_sec,spectral_stats_rows,spectral_h_mean,spectral_h_rmse,spectral_h_med,spectral_pass_rate,h13_stats_rows,h13_h_mean,h13_h_rmse,h13_h_med,h13_pass_rate,plot_spectral_png,stats_spectral_csv,samples_spectral_csv,plot_h13_png,stats_h13_csv,samples_h13_csv,gen_log,recon_log,eval_spectral_log,eval_h13_log,roscore_log" > "$summary_csv"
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
  local eval_spec_pid="$5"
  local eval_h13_pid="$6"

  common_kill_pids "$eval_h13_pid" "$eval_spec_pid" "$recon_pid" "$gen_pid"
  common_kill_ros_nodes "$uri" /spectral/wave_reconstruction_eval /spectral/wave_reconstruction_csv_logger /h13/wave_reconstruction_eval /h13/wave_reconstruction_csv_logger /livox_wave_processor /wave_irregular_publisher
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
  spectral_dir="$case_dir/spectral"
  h13_dir="$case_dir/h13"
  mkdir -p "$spectral_dir" "$h13_dir"

  prefix_s="${case_id}_${run_tag}_sig_spectral"
  prefix_h="${case_id}_${run_tag}_sig_h13"
  gen_log="$case_dir/${case_id}_${run_tag}.gen.log"
  recon_log="$case_dir/${case_id}_${run_tag}.recon.log"
  eval_spec_log="$spectral_dir/${prefix_s}.eval.log"
  eval_h13_log="$h13_dir/${prefix_h}.eval.log"
  roscore_log="$case_dir/${case_id}_${run_tag}.roscore.log"
  stats_s_csv="$spectral_dir/${prefix_s}_stats.csv"
  samples_s_csv="$spectral_dir/${prefix_s}_samples.csv"
  plot_s_png="$spectral_dir/${prefix_s}_summary.png"
  stats_h_csv="$h13_dir/${prefix_h}_stats.csv"
  samples_h_csv="$h13_dir/${prefix_h}_samples.csv"
  plot_h_png="$h13_dir/${prefix_h}_summary.png"

  ros_port=$((15020 + idx))
  uri="http://127.0.0.1:${ros_port}"

  echo "=== CASE ${case_id} (${case_label}) START ==="
  echo "output: $case_dir"

  roscore -p "$ros_port" > "$roscore_log" 2>&1 &
  roscore_pid=$!

  if [[ "$(common_wait_master_ready "$uri" 45)" != "1" ]]; then
    echo "[WARN] roscore not ready: $uri"
    cleanup_case "$uri" "$roscore_pid" "" "" "" ""
    echo "${case_id},${case_label},${run_sec},0,nan,nan,nan,nan,0,nan,nan,nan,nan,${plot_s_png},${stats_s_csv},${samples_s_csv},${plot_h_png},${stats_h_csv},${samples_h_csv},${gen_log},${recon_log},${eval_spec_log},${eval_h13_log},${roscore_log}" >> "$summary_csv"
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
    > "$recon_log" 2>&1 &
  recon_pid=$!

  env ROS_MASTER_URI="$uri" ROS_HOSTNAME=127.0.0.1 \
    roslaunch chapter10_tutorials wave_reconstruction_eval.launch \
    eval_ns:=spectral \
    csv_output_dir:="$spectral_dir" \
    csv_prefix:="$prefix_s" \
    eval_mode:=sig \
    est_topic:=/wave/params_sig \
    eval_sig_truth_mode:=spectral \
    eval_error_topic:=/wave/params_error_sig_spectral \
    eval_stats_topic:=/wave/params_error_stats_sig_spectral \
    eval_plot_layout:=sig_attachment_hs_pct \
    > "$eval_spec_log" 2>&1 &
  eval_spec_pid=$!

  env ROS_MASTER_URI="$uri" ROS_HOSTNAME=127.0.0.1 \
    roslaunch chapter10_tutorials wave_reconstruction_eval.launch \
    eval_ns:=h13 \
    csv_output_dir:="$h13_dir" \
    csv_prefix:="$prefix_h" \
    eval_mode:=sig \
    est_topic:=/wave/params_sig \
    eval_sig_truth_mode:=h13 \
    eval_error_topic:=/wave/params_error_sig_h13 \
    eval_stats_topic:=/wave/params_error_stats_sig_h13 \
    eval_plot_layout:=sig_attachment_hs_pct \
    > "$eval_h13_log" 2>&1 &
  eval_h13_pid=$!

  common_wait_topic_ready "$uri" "/wave/summary_gen" 120 >/dev/null || true
  common_wait_topic_ready "$uri" "/wave/params_sig" 120 >/dev/null || true

  echo "running ${run_sec}s ..."
  sleep "$run_sec"

  cleanup_case "$uri" "$roscore_pid" "$gen_pid" "$recon_pid" "$eval_spec_pid" "$eval_h13_pid"

  read spectral_stats_rows spectral_h_mean spectral_h_rmse spectral_h_med spectral_pass_rate <<< "$(parse_last_stats "$stats_s_csv")"
  read h13_stats_rows h13_h_mean h13_h_rmse h13_h_med h13_pass_rate <<< "$(parse_last_stats "$stats_h_csv")"

  echo "${case_id},${case_label},${run_sec},${spectral_stats_rows},${spectral_h_mean},${spectral_h_rmse},${spectral_h_med},${spectral_pass_rate},${h13_stats_rows},${h13_h_mean},${h13_h_rmse},${h13_h_med},${h13_pass_rate},${plot_s_png},${stats_s_csv},${samples_s_csv},${plot_h_png},${stats_h_csv},${samples_h_csv},${gen_log},${recon_log},${eval_spec_log},${eval_h13_log},${roscore_log}" >> "$summary_csv"

  if [[ -f "$plot_s_png" ]]; then
    cp -f "$plot_s_png" "$latest_dir/${case_id}_spectral_summary.png"
  fi
  if [[ -f "$plot_h_png" ]]; then
    cp -f "$plot_h_png" "$latest_dir/${case_id}_h13_summary.png"
  fi
  if [[ -f "$stats_s_csv" ]]; then
    cp -f "$stats_s_csv" "$latest_dir/${case_id}_spectral_stats.csv"
  fi
  if [[ -f "$stats_h_csv" ]]; then
    cp -f "$stats_h_csv" "$latest_dir/${case_id}_h13_stats.csv"
  fi

  echo "=== CASE ${case_id} DONE: spectral_rmse=${spectral_h_rmse}, h13_rmse=${h13_h_rmse} ==="
  idx=$((idx + 1))
  sleep 2
done

echo "All cases done."
echo "summary: $summary_csv"
echo "output_dir: $base_out"

cp -f "$summary_csv" "$latest_dir/summary_dual_sig.csv"
{
  echo "# latest dual-sig 4-sea-state run"
  echo "run_dir=$base_out"
  echo "summary=$summary_csv"
  echo "generated_at=$(date '+%Y-%m-%d %H:%M:%S')"
} > "$latest_dir/latest_dual_sig_run.txt"
echo "latest_dir: $latest_dir"