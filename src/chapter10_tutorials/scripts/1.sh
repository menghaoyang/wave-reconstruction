#!/bin/bash

# 自启动友好版：
# 1) 显式加载 ROS 环境（systemd 非交互 shell 下可用）
# 2) 去掉 sudo 依赖，避免卡在密码提示
# 3) 每个窗口输出到独立日志，便于定位失败步骤

set -u

ROS_SETUP="source /opt/ros/noetic/setup.bash"
LOG_DIR="/home/ouc/catkin_ws/logs/wave_stack"
TS="$(date +%Y%m%d_%H%M%S)"
MASTER_LOG="$LOG_DIR/launcher_${TS}.log"

mkdir -p "$LOG_DIR"

launch_term() {
	local title="$1"
	local logfile="$2"
	local cmd="$3"
	echo "[$(date '+%F %T')] LAUNCH $title" | tee -a "$MASTER_LOG" >> "$logfile"
	gnome-terminal --title="$title" -- bash -lc "echo '[BEGIN] $title'; $cmd 2>&1 | tee -a '$logfile'; echo '[END] $title'; exec bash" \
		>> "$MASTER_LOG" 2>&1
	local rc=$?
	echo "[$(date '+%F %T')] LAUNCH_RC $title rc=$rc" >> "$MASTER_LOG"
}

launch_term "roscore" "$LOG_DIR/roscore_${TS}.log" "
	$ROS_SETUP
	roscore
"
sleep 1s

launch_term "imu" "$LOG_DIR/imu_${TS}.log" "
	$ROS_SETUP
	cd ~/wit/wit_ros_ws
	if [ ! -r /dev/ttyUSB0 ] || [ ! -w /dev/ttyUSB0 ]; then
		echo '[WARN] /dev/ttyUSB0 权限不足，请通过 udev 规则或用户组方式授权（避免在自启动脚本里 sudo）。'
	fi
	source devel/setup.bash
	roslaunch wit_ros_imu wit_imu.launch
"

sleep 1s

launch_term "livox_launch" "$LOG_DIR/livox_${TS}.log" "
	$ROS_SETUP
	cd ~/ws_livox
	source devel/setup.bash
	roslaunch livox_ros_driver2 rviz_HAP.launch
"

sleep 1s

launch_term "wave" "$LOG_DIR/wave_${TS}.log" "
	$ROS_SETUP
	export ROS_PACKAGE_PATH=/home/ouc/catkin_ws/src:\$ROS_PACKAGE_PATH
	roslaunch chapter10_tutorials wave_reconstruction.launch
"

sleep 1s
