#!/usr/bin/env bash
# 将「双路 UDP 补丁」部署到 A 机 (192.168.2.51)
# 用法: bash deploy_to_a.sh        (A 机上生成器必须已停止)
set -euo pipefail

A=ouc@192.168.2.51
SRC_DIR=/home/ouc/catkin_ws/src/chapter10_tutorials/src
LAUNCH_DIR=/home/ouc/catkin_ws/src/chapter10_tutorials/launch
STAMP=$(date +%Y%m%d_%H%M%S)
HERE=$(cd "$(dirname "$0")" && pwd)

echo "=== 1/4 检查 A 机生成器是否已停止 ==="
if ssh -o BatchMode=yes "$A" 'pgrep -f wave_irregular_publisher >/dev/null'; then
    echo "✗ A 机上仍有 wave_irregular_publisher 进程，请先停止实验再部署"
    exit 1
fi
echo "✓ 生成器已停止"

echo "=== 2/4 备份 A 机现有文件 ==="
ssh -o BatchMode=yes "$A" "
  cp $SRC_DIR/wave_irregular_publisher.py      $SRC_DIR/wave_irregular_publisher.py.bak_$STAMP
  cp $LAUNCH_DIR/wave_irregular_publisher_udp.launch $LAUNCH_DIR/wave_irregular_publisher_udp.launch.bak_$STAMP
"
echo "✓ 备份后缀 .bak_$STAMP"

echo "=== 3/4 上传补丁文件 ==="
scp -q "$HERE/a_dual_publisher.py" "$A:$SRC_DIR/wave_irregular_publisher.py"
scp -q "$HERE/a_dual_udp.launch"   "$A:$LAUNCH_DIR/wave_irregular_publisher_udp.launch"
ssh -o BatchMode=yes "$A" "chmod +x $SRC_DIR/wave_irregular_publisher.py"
echo "✓ 上传完成"

echo "=== 4/4 A 机语法校验 ==="
ssh -o BatchMode=yes "$A" "python3 -m py_compile $SRC_DIR/wave_irregular_publisher.py && echo '✓ A 机语法检查通过'"

cat <<EOF

部署完成。启动方式（保留原单路参数，仅追加第二路）：

  roslaunch chapter10_tutorials wave_irregular_publisher_udp.launch \\
    hs:=4.0 issc_n_components:=10 udp2_enable:=true \\
    udp2_target_ip:=192.168.2.150 udp2_hs:=1.0 udp2_dir_deg:=45.0

回滚：

  ssh $A 'cp $SRC_DIR/wave_irregular_publisher.py.bak_$STAMP $SRC_DIR/wave_irregular_publisher.py'
  ssh $A 'cp $LAUNCH_DIR/wave_irregular_publisher_udp.launch.bak_$STAMP $LAUNCH_DIR/wave_irregular_publisher_udp.launch'
EOF
