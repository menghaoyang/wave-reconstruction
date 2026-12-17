#!/usr/bin/env bash
# 启动 Livox HAP 雷达驱动 + RViz，同时启动 WIT IMU 驱动 + 测波端（重建）
# 用法: ./start_rviz_HAP.sh [rviz_HAP.launch 参数...]
# 例如: ./start_rviz_HAP.sh data_src:=1 lvx_file_path:=/data/test.lvx
# IMU 参数通过 WIT_ARGS 传入，例如: WIT_ARGS="type:=normal" ./start_rviz_HAP.sh
# 测波端默认随雷达一起启动，参数全部取自 wave_reconstruction.launch 默认值；
# 需要跳过测波端时用 WAVE_ENABLE=0 ./rviz_HAP_imu.sh

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LIVOX_WS="/home/ouc/livox_ws"
WIT_WS="/home/ouc/wit/wit_ros_ws"
ROS_PREFIX="/opt/ros/noetic"

source "${ROS_PREFIX}/setup.bash"

for ws in "$SCRIPT_DIR" "$LIVOX_WS" "$WIT_WS"; do
    if [[ ! -f "${ws}/devel/setup.bash" ]]; then
        echo "未找到 ${ws}/devel/setup.bash，请先编译工作空间：" >&2
        echo "  cd ${ws} && catkin_make" >&2
        exit 1
    fi
    source "${ws}/devel/setup.bash"
done

# 后 source 的工作空间会把这些变量覆盖成只含自身，必须显式合并各工作空间，
# 否则 roslaunch 找不到其它工作空间的包和可执行文件
export CMAKE_PREFIX_PATH="${SCRIPT_DIR}/devel:${LIVOX_WS}/devel:${WIT_WS}/devel:${ROS_PREFIX}:${CMAKE_PREFIX_PATH}"
export ROS_PACKAGE_PATH="${SCRIPT_DIR}/src:${LIVOX_WS}/src:${WIT_WS}/src:${ROS_PREFIX}/share:${ROS_PACKAGE_PATH}"
export LD_LIBRARY_PATH="${SCRIPT_DIR}/devel/lib:${LIVOX_WS}/devel/lib:${WIT_WS}/devel/lib:${ROS_PREFIX}/lib:${LD_LIBRARY_PATH}"
export PYTHONPATH="${SCRIPT_DIR}/devel/lib/python3/dist-packages:${LIVOX_WS}/devel/lib/python3/dist-packages:${WIT_WS}/devel/lib/python3/dist-packages:${ROS_PREFIX}/lib/python3/dist-packages:${PYTHONPATH}"

read -r -a wit_args <<< "${WIT_ARGS:-}"

pids=()
cleanup() {
    trap - EXIT INT TERM
    for pid in "${pids[@]}"; do
        kill "$pid" 2>/dev/null || true
    done
    wait 2>/dev/null || true
}
trap cleanup EXIT INT TERM

# 第一个 launch 负责拉起 ROS master，第二个必须等 master 就绪后再启动，
# 否则两个 roslaunch 会同时抢占 11311 端口导致其中一个退出
roslaunch "${LIVOX_WS}/src/livox_ros_driver2/launch_ROS1/rviz_HAP.launch" "$@" &
pids+=($!)

for _ in $(seq 1 60); do
    rosparam list >/dev/null 2>&1 && break
    sleep 0.5
done

roslaunch --wait "${WIT_WS}/src/launch/wit_imu.launch" "${wit_args[@]}" &
pids+=($!)

# 测波端：重建/参数估计节点
#   - 输入：雷达 /livox/lidar + IMU /wit/imu（wave_reconstruction.launch 默认值）
#   - 输出：/wave/params、/wave/grid_stats、/wave/lse_spectrum 等
#   - 视场裁剪等参数全部使用 wave_reconstruction.launch 默认值
#   - WAVE_ENABLE=0 可整体跳过
if [[ "${WAVE_ENABLE:-1}" != "0" ]]; then
    WAVE_LAUNCH="${SCRIPT_DIR}/src/chapter10_tutorials/launch/wave_reconstruction.launch"
    if [[ -f "$WAVE_LAUNCH" ]]; then
        roslaunch --wait "$WAVE_LAUNCH" &
        pids+=($!)
    else
        echo "未找到测波端 launch 文件: $WAVE_LAUNCH（已跳过）" >&2
    fi
fi

set +e
# 只等待主进程（雷达+RViz）：它退出时统一清理；IMU 驱动异常退出不影响雷达
wait "${pids[0]}"
