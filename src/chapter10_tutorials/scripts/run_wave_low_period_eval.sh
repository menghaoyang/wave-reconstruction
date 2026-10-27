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

ros_port="${3:-}"
if [[ -z "$ros_port" ]]; then
	ros_port="$((15140 + RANDOM % 400))"
fi
common_require_int "ros_port" "$ros_port"

case_id="low"
case_label="Low Sea State"
components="[[0.10,47.0,5.5,-6.0,0.0],[0.08,39.0,5.0,8.0,0.0],[0.07,30.0,4.4,3.0,0.0],[0.06,58.0,6.1,-12.0,0.0],[0.05,70.0,6.7,10.0,0.0]]"

base_out="/home/ouc/catkin_ws/wave_eval/low_period_eval_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$base_out"

prefix="${case_id}_${run_tag}_period"
gen_log="$base_out/${case_id}_${run_tag}.gen.log"
recon_log="$base_out/${case_id}_${run_tag}.recon.log"
eval_log="$base_out/${prefix}.eval.log"
roscore_log="$base_out/${case_id}_${run_tag}.roscore.log"
stats_csv="$base_out/${prefix}_stats.csv"
samples_csv="$base_out/${prefix}_samples.csv"
zc_probe_csv="$base_out/${prefix}_zc_probe.csv"
plot_png="$base_out/${prefix}_summary.png"

uri="http://127.0.0.1:${ros_port}"

cleanup_case() {
	local uri_local="$1"
	local roscore_pid="$2"
	local gen_pid="$3"
	local recon_pid="$4"
	local eval_pid="$5"

	common_kill_pids "$eval_pid" "$recon_pid" "$gen_pid"
	common_kill_ros_nodes "$uri_local" /period/wave_reconstruction_eval /period/wave_reconstruction_csv_logger /livox_wave_processor /wave_irregular_publisher
	common_kill_pids "$roscore_pid"
}

echo "=== CASE ${case_id} (${case_label}) START ==="
echo "output: $base_out"

roscore -p "$ros_port" > "$roscore_log" 2>&1 &
roscore_pid=$!

if [[ "$(common_wait_master_ready "$uri" 45)" != "1" ]]; then
	echo "[WARN] roscore not ready: $uri" >&2
	cleanup_case "$uri" "$roscore_pid" "" "" ""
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
	> "$recon_log" 2>&1 &
recon_pid=$!

env ROS_MASTER_URI="$uri" ROS_HOSTNAME=127.0.0.1 \
	roslaunch chapter10_tutorials wave_reconstruction_eval.launch \
	eval_ns:=period \
	csv_output_dir:="$base_out" \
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

common_wait_topic_ready "$uri" /wave/summary_gen 120 >/dev/null || true
common_wait_topic_ready "$uri" /wave/params_zc 120 >/dev/null || true

echo "running ${run_sec}s ..."
sleep "$run_sec"

cleanup_case "$uri" "$roscore_pid" "$gen_pid" "$recon_pid" "$eval_pid"

echo "=== CASE ${case_id} DONE ==="
echo "output_dir: $base_out"
echo "stats_csv: $stats_csv"
echo "samples_csv: $samples_csv"
echo "zc_probe_csv: $zc_probe_csv"
echo "plot_png: $plot_png"