#!/usr/bin/env bash
# 启动 Livox 雷达驱动（自带 RViz）+ WIT IMU 驱动，master 就绪后再启动测波端。
#
# 链路：
#   livox_lidar_rviz.launch → /livox/lidar (PointCloud2)、/livox/imu (sensor_msgs/Imu)
#                              + RViz(display_lidar_points.rviz)
#   wit_imu.launch          → /wit/imu (sensor_msgs/Imu)
#   wave_reconstruction     → 静态纵倾 60° → /livox/imu 动态姿态补偿 → 波要素
#
# 用法：./start_wave_livox.sh
# 开机自启：
#   带图形（RViz）：deploy/install_desktop_autostart.sh（登录桌面后自动启动，无需 sudo）
#   无图形：        deploy/install_autostart.sh（systemd，需 sudo）
# 说明：测波参数全部由 wave_reconstruction.launch 的默认值决定，本脚本只负责按顺序启动。
#      Livox 的 RViz 已自带，默认不再另开：
#      RVIZ_ENABLE=0(默认) / 1(额外开测波专用 RViz，节点名 wave_rviz) / auto(有 DISPLAY 则开)

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LIVOX_WS="/home/ouc/tele_ws"
WIT_WS="/home/ouc/wit/wit_ros_ws"
ROS_PREFIX="/opt/ros/noetic"
LIVOX_LAUNCH="${LIVOX_WS}/src/livox_ros_driver/livox_ros_driver/launch/livox_lidar_rviz.launch"
WIT_IMU_LAUNCH="${WIT_WS}/src/launch/wit_imu.launch"

# ── 可调参数（只包含**启动器自身**的行为，不含测波参数）─────────────────
# 设计原则（R6.25）：本脚本**不负责向 ROS 传参**。
#   所有测波参数（LSE 窗/周期、ZC 节流、梯度降频、分析频率上限、静态倾角、
#   仿真开关、排障开关等）一律由 wave_reconstruction.launch 的默认值决定，
#   需要改就改 launch。理由：脚本传参会与 launch 默认值隐式分叉——历史上就出现
#   过 launch 默认 120 s、脚本覆盖 300 s，导致「直接 roslaunch」和「跑本脚本」
#   产出的数据口径不同（120 s 窗下 LSE Tp 变异 66.8%）。
#   下方变量只影响脚本自身：硬件预检地址、日志目录、是否额外开测波 RViz、
#   是否做启动后健康自检。
# 硬件预检
if [[ -n "${WIT_PORT:-}" ]]; then
    :
elif [[ -e /dev/ttyUSB0 ]]; then
    WIT_PORT="/dev/ttyUSB0"
elif [[ -e /dev/ttyUSB1 ]]; then
    WIT_PORT="/dev/ttyUSB1"
else
    WIT_PORT="/dev/ttyUSB0"
fi
LIVOX_IP="${LIVOX_IP:-192.168.1.196}"
# 启动后自动健康自检（1=开）
HEALTH_CHECK="${HEALTH_CHECK:-1}"

LOG_DIR="${LOG_DIR:-/tmp/wave_livox_logs}"

source "${ROS_PREFIX}/setup.bash"

for ws in "$LIVOX_WS" "$WIT_WS" "$SCRIPT_DIR"; do
    if [[ ! -f "${ws}/devel/setup.bash" ]]; then
        echo "未找到 ${ws}/devel/setup.bash，请先编译工作空间：" >&2
        echo "  cd ${ws} && catkin_make" >&2
        exit 1
    fi
    source "${ws}/devel/setup.bash"
done

# 后 source 的工作空间会把这些变量覆盖成只含自身，必须显式合并，否则
# roslaunch 找不到其它工作空间的包（livox_ros_driver / wit_ros_imu / chapter10_tutorials）
export CMAKE_PREFIX_PATH="${SCRIPT_DIR}/devel:${LIVOX_WS}/devel:${WIT_WS}/devel:${ROS_PREFIX}:${CMAKE_PREFIX_PATH}"
export ROS_PACKAGE_PATH="${SCRIPT_DIR}/src:${LIVOX_WS}/src:${WIT_WS}/src:${ROS_PREFIX}/share:${ROS_PACKAGE_PATH}"
export LD_LIBRARY_PATH="${SCRIPT_DIR}/devel/lib:${LIVOX_WS}/devel/lib:${WIT_WS}/devel/lib:${ROS_PREFIX}/lib:${LD_LIBRARY_PATH}"
export PYTHONPATH="${SCRIPT_DIR}/devel/lib/python3/dist-packages:${LIVOX_WS}/devel/lib/python3/dist-packages:${WIT_WS}/devel/lib/python3/dist-packages:${ROS_PREFIX}/lib/python3/dist-packages:${PYTHONPATH}"

pids=()
cleanup() {
    trap - EXIT INT TERM
    # R6.35：**先直接**让 rosbag record 收尾。
    # 实测只把 SIGINT 发给 roslaunch 不够——roslaunch 关闭节点时来不及让
    # recorder.close() 走完，rosbag 仍被 SIGTERM 打死，留下 100+ MB 的
    # `<...>.bag.active`（索引没写，必须 rosbag reindex 才能读）。
    # rosbag 只认 SIGINT：收到才把 chunk 索引落盘并正常关闭文件。
    local bagpids
    bagpids=$(pgrep -f "rosbag record" 2>/dev/null || true)
    if [[ -n "$bagpids" ]]; then
        # shellcheck disable=SC2086
        kill -INT $bagpids 2>/dev/null || true
        for _ in $(seq 1 80); do          # 最多等 20 s
            pgrep -f "rosbag record" >/dev/null 2>&1 || break
            sleep 0.25
        done
        pkill -TERM -f "rosbag record" 2>/dev/null || true
        sleep 0.3
    fi
    # 再通知 roslaunch 优雅关闭（SIGINT 会层层传到各节点）
    for pid in "${pids[@]}"; do
        kill -INT "$pid" 2>/dev/null || true
    done
    for _ in $(seq 1 40); do
        local alive=0
        for pid in "${pids[@]}"; do
            kill -0 "$pid" 2>/dev/null && alive=1
        done
        [[ $alive -eq 0 ]] && break
        sleep 0.25
    done
    for pid in "${pids[@]}"; do
        kill -TERM "$pid" 2>/dev/null || true
    done
    wait 2>/dev/null || true
    # 等 11311 真正释放，否则紧接着重启会因端口占用失败
    for _ in $(seq 1 20); do
        ss -ltn 2>/dev/null | grep -q ":11311 " || break
        sleep 0.5
    done
}
trap cleanup EXIT INT TERM

# 启动前预检：三类"静默失败"必须在启动前拦住
fail() { echo "✗ $*" >&2; exit 1; }

preflight() {
    # 1) 端口占用：上次 rosmaster 未退时，Livox launch 会失败且报错难懂
    if ss -ltn 2>/dev/null | grep -q ":11311 "; then
        fail "11311 已被占用（残留 rosmaster）。请先停止后再启动：\n     pgrep -af 'rosmaster|roscore'\n     pkill -f 'rosmaster --core' ; pkill -f 'roscore'"
    fi

    # 2) 串口权限：用户不在 dialout 组时，重启后 /dev/ttyUSB0 变 660 且 WIT IMU
    #    会静默无数据（/wit/imu 话题存在但没有消息），最难排查。
    if [[ ! -e "$WIT_PORT" ]]; then
        fail "找不到 WIT 串口 $WIT_PORT。请确认 IMU 已插入（ls /dev/ttyUSB*）"
    fi
    if [[ ! -r "$WIT_PORT" || ! -w "$WIT_PORT" ]]; then
        fail "无 $WIT_PORT 读写权限（当前组：$(id -Gn)）。永久修复：\n     sudo usermod -aG dialout $USER   # 需重新登录生效\n  临时应急：\n     sudo chmod a+rw $WIT_PORT"
    fi

    # 3) Livox 连通性：不阻塞启动，但提前提示
    if ! ping -c 1 -W 1 "$LIVOX_IP" >/dev/null 2>&1; then
        echo "⚠ Livox $LIVOX_IP 不可达，仍尝试启动（请检查网线与网段）" >&2
    fi
}

if [[ ! -f "$LIVOX_LAUNCH" ]]; then
    echo "未找到雷达 launch: $LIVOX_LAUNCH" >&2
    exit 1
fi
if [[ ! -f "$WIT_IMU_LAUNCH" ]]; then
    echo "未找到 IMU launch: $WIT_IMU_LAUNCH" >&2
    exit 1
fi

preflight
mkdir -p "$LOG_DIR"
echo "日志目录: $LOG_DIR"

# 1) 雷达驱动（自带 RViz，同时负责拉起 ROS master）
#    无图形环境（无 DISPLAY，如 systemd 开机自启）时关掉 Livox 自带的 RViz，
#    否则它会因打不开显示而不断 respawn。
livox_args=()
if [[ -z "${DISPLAY:-}" ]]; then
    livox_args+=("rviz_enable:=false")
fi
echo "[1/3] 启动 Livox 驱动: $LIVOX_LAUNCH"
roslaunch "$LIVOX_LAUNCH" "${livox_args[@]}" > "$LOG_DIR/livox.log" 2>&1 &
pids+=($!)

# 2) 等 master 就绪，避免两个 roslaunch 抢 11311
for _ in $(seq 1 60); do
    rosparam list >/dev/null 2>&1 && break
    sleep 0.5
done

# 3) WIT IMU 驱动（/wit/imu）
echo "[2/3] 启动 WIT IMU: $WIT_IMU_LAUNCH"
roslaunch --wait "$WIT_IMU_LAUNCH" port:="$WIT_PORT" > "$LOG_DIR/wit.log" 2>&1 &
pids+=($!)

# 4) 测波端：/livox/lidar + /livox/imu，先静态倾角，再 IMU 动态补偿
echo "[3/3] 启动测波端: wave_reconstruction.launch（参数全部取自 launch 默认值）"
# 统一 session 标签：主节点（bag/metrics）与十口径 CSV 记录器共用同一会话目录，
# 否则两节点各自 datetime.now() 建目录，启动相差 1 s 就会把 bag 与 CSV 拆到两个目录。
export WAVE_SESSION_TAG="$(date +%Y-%m-%d_%H%M%S)"
echo "      session=$WAVE_SESSION_TAG"
# R6.25：不向 roslaunch 传任何测波参数。要改参数请直接改
# src/chapter10_tutorials/launch/wave_reconstruction.launch 的 <arg default=...>。
roslaunch --wait chapter10_tutorials wave_reconstruction.launch \
    > "$LOG_DIR/wave.log" 2>&1 &
pids+=($!)

cat <<'EOF'
已启动。自检命令：
  rostopic hz /livox/lidar            # 点云（10 Hz）
  rostopic hz /livox/imu              # 内置 IMU（约 200 Hz）
  rostopic hz /wit/imu                # WIT IMU
  rostopic hz /livox/lidar_rotated    # 静态 60° 补偿后
  rostopic hz /livox/lidar_compensated # 静态 + 动态补偿后
  rostopic echo /wave/params          # 波要素输出
RViz：Livox launch 已自动打开（display_lidar_points.rviz）；
  把 File -> Open Config 切到测波配置即可看补偿点云：
  $(rospack find chapter10_tutorials)/rviz/wave_fit_surface_view.rviz
  或直接跑：rosrun rviz rviz -d $(rospack find chapter10_tutorials)/rviz/wave_fit_surface_view.rviz __name:=wave_rviz
EOF

# 5) 测波专用 RViz（可选）：Livox 的 launch 已自带 RViz，默认不再额外启动。
#    需要看 静态/静态+动态 补偿后的点云时：RVIZ_ENABLE=1 ./start_wave_livox.sh
#    也可在已打开的 RViz 里 File -> Open Config 选 wave_fit_surface_view.rviz。
#    额外启动时用 __name:=wave_rviz，避免与 Livox 启的 rviz 节点同名冲突。
RVIZ_ENABLE="${RVIZ_ENABLE:-0}"
RVIZ_CFG="${SCRIPT_DIR}/src/chapter10_tutorials/rviz/wave_fit_surface_view.rviz"
launch_rviz=0
if [[ "$RVIZ_ENABLE" == "1" || "$RVIZ_ENABLE" == "true" ]]; then
    launch_rviz=1
elif [[ "$RVIZ_ENABLE" == "auto" && -n "${DISPLAY:-}" ]]; then
    launch_rviz=1
fi
if [[ "$launch_rviz" == "1" && -f "$RVIZ_CFG" ]] && command -v rviz >/dev/null 2>&1; then
    echo "启动测波 RViz: $RVIZ_CFG"
    rviz -d "$RVIZ_CFG" __name:=wave_rviz > /tmp/wave_rviz.log 2>&1 &
    pids+=($!)
fi

# ── 启动后自动健康自检 ────────────────────────────────────────────────
# 只打印"自检命令"不够：节点活着但话题没数据是最常见的静默故障
# （例如 WIT 串口无权限、Livox 网段不对）。这里启动后自动核验一遍。
# 注意 rostopic 的 stdout 被管道接走时会整块缓冲，必须落文件再读。
rate_of() {   # $1=topic $2=秒数 → 输出平均频率，无数据则输出空
    local f; f="$(mktemp)"
    timeout "$2" rostopic hz "$1" > "$f" 2>&1 || true
    grep -m1 "average rate" "$f" | grep -oE "[0-9]+(\.[0-9]+)?" | head -1
    rm -f "$f"
}

# 带重试的速率门：补偿话题要等 IMU 零偏标定完成（1200 帧预热 + 600 样本，
# 实测约 3 min）才开始发布，固定 sleep 会误报故障。
wait_rate() {   # $1=topic $2=最低Hz $3=最长等待秒
    local topic="$1" min="$2" deadline=$(( SECONDS + $3 )) r
    while (( SECONDS < deadline )); do
        r="$(rate_of "$topic" 10)"
        if [[ -n "$r" ]] && awk -v a="$r" -v b="$min" 'BEGIN{exit !(a>=b)}'; then
            printf "  ✓ %-32s %6.2f Hz\n" "$topic" "$r"; return 0
        fi
        sleep 5
    done
    printf "  ✗ %-32s 超时（无数据或低于 %s Hz）\n" "$topic" "$min"
    return 1
}

wait_topic() {  # $1=topic $2=最长等待秒
    local topic="$1" deadline=$(( SECONDS + $2 )) f
    while (( SECONDS < deadline )); do
        f="$(mktemp)"
        timeout 12 rostopic echo -n1 "$topic" > "$f" 2>&1
        if grep -q "data:" "$f"; then rm -f "$f"; echo "  ✓ $topic 有输出"; return 0; fi
        rm -f "$f"
        sleep 8
    done
    echo "  ✗ $topic 超时无输出"; return 1
}

health_check() {
    set +e
    local bad=0
    sleep 20
    echo
    echo "── 自动健康自检 ────────────────────────"
    wait_rate /livox/lidar              8  60  || bad=1
    wait_rate /livox/imu              150  60  || bad=1
    wait_rate /wit/imu                 10  60  || bad=1
    echo "      等待 IMU 零偏预热 + 动态补偿首帧（最长 240 s）…"
    wait_rate /livox/lidar_compensated  8 240  || bad=1
    # R6.24：改查 /wave/params_udp 而不是 /wave/params。
    # /wave/params 属于 FFT 网格重构路径，受 analyze_grid_enable 控制，
    # 而该参数默认 False（现行十口径方案走探针/LSE 路径，不用 FFT 网格），
    # 所以 /wave/params 永远不出数——原自检每次开机都会误报 ⚠。
    # /wave/params_udp = [Tp, Hs, dir] 是真正对外 UDP 发送的那三个量。
    wait_topic /wave/params_udp          240  || bad=1
    if [[ "$bad" -eq 0 ]]; then
        echo "全部正常 √"
    else
        echo "⚠ 存在异常，查日志: $LOG_DIR/  (livox.log / wit.log / wave.log)"
    fi
    echo "────────────────────────────────────────"
}

set +e
if [[ "$HEALTH_CHECK" == "1" ]]; then
    health_check &
fi

# 只等待雷达驱动：它退出（或被 Ctrl+C）时统一清理所有子进程
wait "${pids[0]}"
