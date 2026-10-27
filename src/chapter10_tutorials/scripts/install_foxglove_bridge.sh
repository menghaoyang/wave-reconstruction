#!/usr/bin/env bash
# =====================================================================
# install_foxglove_bridge.sh
# 安装 foxglove_bridge（ROS Noetic）并验证
# 用法：bash install_foxglove_bridge.sh
# =====================================================================
set -e

echo "[1/3] 安装 ros-noetic-foxglove-bridge ..."
sudo apt-get update -q
sudo apt-get install -y ros-noetic-foxglove-bridge

echo "[2/3] 验证安装 ..."
source /opt/ros/noetic/setup.bash
rospack find foxglove_bridge

echo "[3/3] 下载 Foxglove Studio 桌面客户端（可选）..."
echo "  访问 https://foxglove.dev/download 下载对应平台安装包。"
echo "  或在岸上机器的浏览器直接打开 https://studio.foxglove.dev"
echo ""
echo "安装完成。船上运行："
echo "  roslaunch chapter10_tutorials wave_reconstruction_foxglove.launch"
echo "岸上连接（WebSocket）："
echo "  ws://<船的IP>:8765"
