#!/usr/bin/env bash
# 安装/卸载开机自启动（systemd 系统服务，无图形环境用这个）。
#
# 安装（需要 root）：  sudo ./deploy/install_autostart.sh
# 卸载（需要 root）：  sudo ./deploy/install_autostart.sh --uninstall
#
# 需要 RViz / 图形界面时请改用：./deploy/install_desktop_autostart.sh（无需 sudo，二选一）
#
# 说明：systemd 服务以 User=ouc 运行，不依赖图形登录会话；ROS 环境由
# start_wave_livox.sh 内部自行 source，无需额外配置。

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
UNIT_SRC="${SCRIPT_DIR}/wave_autostart.service"
UNIT_NAME="wave_autostart.service"
UNIT_DST="/etc/systemd/system/${UNIT_NAME}"

if [[ "${EUID}" -ne 0 ]]; then
    echo "请用 root 运行：" >&2
    echo "  sudo ${BASH_SOURCE[0]} ${1:-}" >&2
    exit 1
fi

if [[ "${1:-}" == "--uninstall" ]]; then
    systemctl disable --now "${UNIT_NAME}" 2>/dev/null || true
    rm -f "${UNIT_DST}"
    systemctl daemon-reload
    echo "已卸载 ${UNIT_NAME}"
    exit 0
fi

if [[ ! -f "${UNIT_SRC}" ]]; then
    echo "未找到 unit 文件: ${UNIT_SRC}" >&2
    exit 1
fi

install -m 0644 "${UNIT_SRC}" "${UNIT_DST}"
systemctl daemon-reload
systemctl enable "${UNIT_NAME}"

echo "已安装并设为开机自启: ${UNIT_DST}"
echo
echo "立即启动：   sudo systemctl start ${UNIT_NAME}"
echo "查看状态：   systemctl status ${UNIT_NAME}"
echo "实时日志：   journalctl -u ${UNIT_NAME} -f"
echo "停止服务：   sudo systemctl stop ${UNIT_NAME}"
echo "取消自启：   sudo systemctl disable ${UNIT_NAME}"
