#!/usr/bin/env bash
set -euo pipefail

source /home/ouc/catkin_ws/devel/setup.bash
source /home/ouc/catkin_ws/src/chapter10_tutorials/scripts/common_launch_runner.sh

run_sec="${1:-1200}"
common_require_int "run_sec" "$run_sec"

method="${METHOD:-fft}"
reconstruction_method="${RECONSTRUCTION_METHOD:-$method}"
sig_enable="${SIG_ENABLE:-true}"
zc_enable="${ZC_ENABLE:-false}"
gen_enable="${GEN_ENABLE:-true}"
csv_prefix_override="${CSV_PREFIX:-}"

cases=(
  "sig_irr_rt_A|220.0|220.0|[[0.10,47.0,5.5,-6.0,0.0],[0.08,39.0,5.0,8.0,0.0],[0.07,30.0,4.4,3.0,0.0],[0.06,58.0,6.1,-12.0,0.0],[0.05,70.0,6.7,10.0,0.0]]"
  "sig_irr_rt_B|240.0|240.0|[[0.18,100.0,8.0,18.0,0.0],[0.15,81.0,7.2,25.0,0.0],[0.13,125.0,9.0,12.0,0.0],[0.11,156.0,10.0,30.0,0.0],[0.10,64.0,6.4,5.0,0.0],[0.09,196.0,11.2,22.0,0.0]]"
  "sig_irr_rt_C|280.0|280.0|[[0.28,156.0,10.0,-28.0,0.0],[0.24,125.0,9.0,-35.0,0.0],[0.22,196.0,11.2,-20.0,0.0],[0.18,225.0,12.0,-40.0,0.0],[0.16,100.0,8.0,-15.0,0.0],[0.14,64.0,6.4,-5.0,0.0]]"
)

run_tag="$(date +%Y%m%d_%H%M%S)"

cleanup_nodes() {
  rosnode kill /wave_reconstruction_csv_logger /wave_reconstruction_eval /wave_reconstruction_eval_fft_test /livox_wave_processor /wave_irregular_publisher >/dev/null 2>&1 || true
}

latest_stats_file() {
  local prefix="$1"
  common_latest_stats_file /home/ouc/catkin_ws/wave_eval "$prefix"
}

for c in "${cases[@]}"; do
  IFS='|' read -r base_prefix gen_len proc_x components <<< "$c"
  prefix_default="${base_prefix}_${run_tag}"
  prefix="${csv_prefix_override:-$prefix_default}"
  echo "\n=== START $prefix ==="
  echo "params: gen_length_x=$gen_len proc_x_max=$proc_x"
  echo "components=$components"

  cleanup_nodes
  sleep 2

  roslaunch chapter10_tutorials wave_reconstruction_eval.launch \
    method:="$method" reconstruction_method:="$reconstruction_method" \
    sig_enable:="$sig_enable" zc_enable:="$zc_enable" gen_enable:="$gen_enable" \
    eval_mode:=sig est_topic:=/wave/params_sig \
    enable_eval_plots:=true eval_plot_layout:=sig_attachment enable_csv_logger:=true \
    csv_prefix:="$prefix" \
    gen_length_x:="$gen_len" proc_x_max:="$proc_x" \
    gen_use_components_arg:=true gen_components:="$components" \
    >/tmp/${prefix}_launch.log 2>&1 &
  launch_pid=$!

  stats=""
  for _ in $(seq 1 60); do
    stats="$(latest_stats_file "$prefix")"
    if [[ -n "$stats" && -f "$stats" ]]; then
      break
    fi
    sleep 2
  done

  if [[ -z "$stats" || ! -f "$stats" ]]; then
    echo "[WARN] stats file not found for $prefix, see /tmp/${prefix}_launch.log"
    kill "$launch_pid" >/dev/null 2>&1 || true
    wait "$launch_pid" >/dev/null 2>&1 || true
    continue
  fi

  echo "stats=$stats"
  first=""
  for _ in $(seq 1 120); do
    first="$(awk -F',' 'NR==2{print $1}' "$stats")"
    if [[ -n "$first" ]]; then
      break
    fi
    sleep 1
  done
  if [[ -z "$first" ]]; then
    echo "[WARN] no data rows yet for $prefix after waiting, see /tmp/${prefix}_launch.log"
    kill "$launch_pid" >/dev/null 2>&1 || true
    wait "$launch_pid" >/dev/null 2>&1 || true
    continue
  fi
  target="$(awk -v a="$first" -v d="$run_sec" 'BEGIN{printf "%.6f", a+d}')"

  while true; do
    last="$(awk -F',' 'END{print $1}' "$stats")"
    if [[ -z "$last" ]]; then
      sleep 2
      continue
    fi
    dur="$(awk -v a="$first" -v b="$last" 'BEGIN{printf "%.1f", b-a}')"
    remain="$(awk -v b="$last" -v t="$target" 'BEGIN{r=t-b; if(r<0) r=0; printf "%.1f", r}')"
    done_flag="$(awk -v b="$last" -v t="$target" 'BEGIN{print (b>=t)?1:0}')"
    echo "progress[$prefix] dur_sec=$dur remain_sec=$remain"
    if [[ "$done_flag" == "1" ]]; then
      break
    fi
    sleep 5
  done

  kill "$launch_pid" >/dev/null 2>&1 || true
  wait "$launch_pid" >/dev/null 2>&1 || true
  cleanup_nodes
  echo "=== DONE $prefix ==="
  echo "output_dir=$(dirname "$stats")"
  echo "plot=$(dirname "$stats")/${prefix}_summary.png"
  sleep 2
done

echo "\nAll cases finished."
