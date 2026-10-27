#!/usr/bin/env bash
# 启动本地实时看板：rosbridge_websocket(9090) + 静态页 HTTP(8090)。
# 用途：绕开 app.foxglove.dev 云端应用（长时接收点云会内存溢出崩溃、且需登录）。
# 页面：http://localhost:8090/wave_live_dashboard.html
set -uo pipefail
source /opt/ros/noetic/setup.bash
source /home/ouc/catkin_ws/devel/setup.bash

DIR=/home/ouc/catkin_ws/src/chapter10_tutorials/scripts
PORT=8090
LOG=/tmp/wave_live_dashboard.log

# 1) rosbridge_websocket
if ! pgrep -f rosbridge_websocket > /dev/null 2>&1; then
  echo "[1/2] 启动 rosbridge_websocket :9090"
  setsid rosrun rosbridge_server rosbridge_websocket \
    _port:=9090 _max_message_size:=40000000 _fragment_timeout:=600 \
    >> "$LOG" 2>&1 < /dev/null &
  sleep 6
else
  echo "[1/2] rosbridge_websocket 已在运行，复用"
fi

# 2) 静态页 HTTP 服务
if ! pgrep -f "http.server $PORT" > /dev/null 2>&1; then
  echo "[2/2] 启动 HTTP 服务 :$PORT"
  setsid bash -c "cd '$DIR' && exec python3 -m http.server $PORT --bind 0.0.0.0" \
    >> "$LOG" 2>&1 < /dev/null &
  sleep 2
else
  echo "[2/2] HTTP 服务已在运行，复用"
fi

echo
echo "看板地址： http://localhost:$PORT/wave_live_dashboard.html"
echo "日志：     $LOG"
