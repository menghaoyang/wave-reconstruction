#!/bin/bash
# 快进时钟链路冒烟：master + fast_clock(N×) + 生成端 + 重建端，全部按仿真时间运行。
# 用法: fast_chain_smoke.sh <speed> <sim_duration> <wait_wall_s>
set -u

SPEED=${1:-5}
SIM_DUR=${2:-1200}
WAIT=${3:-90}
WS=/home/ouc/catkin_ws
PORT=14101
export ROS_MASTER_URI="http://localhost:$PORT"
# shellcheck disable=SC1091
source /opt/ros/noetic/setup.bash
# shellcheck disable=SC1091
source "$WS/devel/setup.bash"

PAT="wave_gen_local_r210.launch|wave_reconstruction.launch|fast_clock.py|roscore -p $PORT|rosmaster --core -p $PORT"

stop_all() {
  local p i
  for p in $(pgrep -f "$PAT"); do kill -INT "$p" 2>/dev/null; done
  for i in $(seq 1 8); do sleep 1; pgrep -f "$PAT" >/dev/null 2>&1 || break; done
  for p in $(pgrep -f "$PAT"); do kill -TERM "$p" 2>/dev/null; done
  sleep 2
  for p in $(pgrep -f "$PAT"); do kill -KILL "$p" 2>/dev/null; done
  sleep 1
}

stop_all
rm -f /tmp/fc_master.log /tmp/fc_clock.log /tmp/fc_gen.log /tmp/fc_rec.log

setsid nohup roscore -p "$PORT" > /tmp/fc_master.log 2>&1 < /dev/null &
for i in $(seq 1 25); do ss -ltn 2>/dev/null | grep -q ":$PORT " && break; sleep 1; done
ss -ltn 2>/dev/null | grep -q ":$PORT " || { echo "MASTER_FAILED"; exit 1; }

# 关键：先以 use_sim_time=false 启动 clock 发布者，再切 true
setsid nohup python3 -u "$WS/tools/fast_clock.py" "$SPEED" "$SIM_DUR" 50 > /tmp/fc_clock.log 2>&1 < /dev/null &
sleep 3
rosparam set /use_sim_time true > /dev/null
echo "use_sim_time=$(rosparam get /use_sim_time) speed=${SPEED}x sim_dur=${SIM_DUR}s"

cd "$WS" || exit 1
setsid nohup roslaunch chapter10_tutorials wave_gen_local_r210.launch \
  hs:=4.0 dir_deg:=45.0 pub_rate_hz:=10 ochi_phase_seed:=42 phase_lock_to_start:=true \
  dir_spread_deg:=32.5 dir_n_sub:=3 \
  gen_length_x:=2.0 x_offset:=-1.0 width_y:=2.0 n_points:=4 \
  ochi_lambda1:=1.5 ochi_lambda2:=3.0 ochi_tp_ratio:=2.0 ochi_frac2:=0.35 n_components:=10 \
  udp_ip:=127.0.0.1 udp_port:=5020 udp_params_port:=5021 > /tmp/fc_gen.log 2>&1 < /dev/null &
sleep 2
setsid nohup roslaunch chapter10_tutorials wave_reconstruction.launch \
  reconstruction_method:=fft fit_only_mode:=false sig_enable:=false zc_enable:=true \
  x_min:=-3.0 x_max:=3.0 y_min:=-3.0 y_max:=3.0 \
  rot_sync_enable:=false rot_compensate_enable:=false imu_zero_enable:=false \
  udp_enable:=false udp_camera_bridge_enable:=false foxglove_enable:=false record_enable:=false \
  zc_probe_radii:=1.5 zc_probe_grid_nx:=1 zc_probe_grid_ny:=1 zc_probe_centers:=0.0,0.0 \
  zc_probe_adaptive_enable:=false zc_probe_min_points:=1 zc_max_period:=25.0 \
  > /tmp/fc_rec.log 2>&1 < /dev/null &

sleep "$WAIT"

echo "--- gen: nodes/log ---"
grep -cE 'PHASE_LOCK|\[SEA_STATE\]' /tmp/fc_gen.log 2>/dev/null || true
grep -iE 'error|traceback' /tmp/fc_gen.log 2>/dev/null | head -3 || true
echo "--- rec: counts ---"
grep -oE 'L1_msg:n=[0-9]+|L5_fft:n=[0-9]+' /tmp/fc_rec.log 2>/dev/null | tail -6
grep -iE 'error|traceback' /tmp/fc_rec.log 2>/dev/null | head -3 || true
echo "--- clock ---"
cat /tmp/fc_clock.log 2>/dev/null | tail -2

stop_all
echo "SMOKE_DONE"
