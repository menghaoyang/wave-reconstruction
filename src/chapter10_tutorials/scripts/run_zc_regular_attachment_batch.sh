#!/usr/bin/env bash
set -euo pipefail

source /home/ouc/catkin_ws/devel/setup.bash
source /home/ouc/catkin_ws/src/chapter10_tutorials/scripts/common_launch_runner.sh

run_sec="${1:-240}"
eval_sig_est_height_mode="${EVAL_SIG_EST_HEIGHT_MODE:-hm0_spec}"
first_row_wait_sec="${FIRST_ROW_WAIT_SEC:-600}"
common_require_int "run_sec" "$run_sec"
common_require_int "FIRST_ROW_WAIT_SEC" "$first_row_wait_sec"

method="${METHOD:-fft}"
reconstruction_method="${RECONSTRUCTION_METHOD:-$method}"
sig_enable="${SIG_ENABLE:-false}"
zc_enable="${ZC_ENABLE:-true}"
gen_enable="${GEN_ENABLE:-true}"
csv_prefix_override="${CSV_PREFIX:-}"

cases=(
  "zc_reg_att_a015_l60_t6|220.0|220.0|0.15|60.0|6.0|0.0|0.0"
  "zc_reg_att_a020_l100_t8|220.0|220.0|0.20|100.0|8.0|0.0|0.0"
  "zc_reg_att_a028_l160_t10|260.0|260.0|0.28|160.0|10.0|0.0|0.0"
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
  IFS='|' read -r base_prefix gen_len proc_x amp wl period dir_deg phase0 <<< "$c"
  prefix_default="${base_prefix}_${eval_sig_est_height_mode}_${run_tag}"
  prefix="${csv_prefix_override:-$prefix_default}"
  echo "\n=== START $prefix ==="
  echo "params: gen_length_x=$gen_len proc_x_max=$proc_x A=$amp L=$wl T=$period dir=$dir_deg phi0=$phase0"

  cleanup_nodes
  sleep 2

  roslaunch chapter10_tutorials wave_reconstruction_eval.launch \
    method:="$method" reconstruction_method:="$reconstruction_method" \
    sig_enable:="$sig_enable" zc_enable:="$zc_enable" gen_enable:="$gen_enable" \
    eval_mode:=sig est_topic:=/wave/params_zc \
    eval_sig_est_height_mode:="$eval_sig_est_height_mode" \
    eval_height_thresh_mode:=relative_gen \
    eval_height_thresh_ratio:=0.05 \
    enable_eval_plots:=true eval_plot_layout:=sig_attachment enable_csv_logger:=true \
    eval_plot_show_gen_td:=true \
    eval_plot_recon_h_index:=0 \
    eval_plot_period_compare_enable:=true \
    eval_plot_recon_period_topic:=/wave/params_zc \
    eval_plot_recon_period_index:=1 \
    csv_prefix:="$prefix" \
    gen_length_x:="$gen_len" proc_x_max:="$proc_x" \
    gen_use_components_arg:=false \
    gen_amp:="$amp" gen_wavelength:="$wl" gen_period:="$period" \
    gen_dir_deg:="$dir_deg" gen_phase0:="$phase0" \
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
  for _ in $(seq 1 "$first_row_wait_sec"); do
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
