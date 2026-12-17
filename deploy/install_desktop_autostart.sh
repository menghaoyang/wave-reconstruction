#!/usr/bin/env bash
# 安装/卸载「登录桌面后自动启动」（需要 RViz / 图形环境时用这个方式）。
#
# 安装：  ./deploy/install_desktop_autostart.sh
# 卸载：  ./deploy/install_desktop_autostart.sh --uninstall
#
# 特点：
#   - 不需要 sudo，写入 ~/.config/autostart/；
#   - 在用户图形会话中启动，自动带上 DISPLAY / XAUTHORITY，RViz 可正常显示；
#   - 延迟 10 s 启动，避开桌面加载高峰；
#   - 日志写到 /tmp/wave_autostart.log。
#
# 注意：与 systemd 版本（deploy/install_autostart.sh）互斥，二选一，否则会重复启动。

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DESKTOP_SRC="${SCRIPT_DIR}/wave_autostart.desktop"
AUTOSTART_DIR="${HOME}/.config/autostart"
DESKTOP_DST="${AUTOSTART_DIR}/wave_autostart.desktop"

if [[ "${1:-}" == "--uninstall" ]]; then
    rm -f "${DESKTOP_DST}"
    echo "已移除 ${DESKTOP_DST}"
    exit 0
fi

if [[ ! -f "${DESKTOP_SRC}" ]]; then
    echo "未找到 ${DESKTOP_SRC}" >&2
    exit 1
fi

mkdir -p "${AUTOSTART_DIR}"
install -m 0644 "${DESKTOP_SRC}" "${DESKTOP_DST}"

if command -v desktop-file-validate >/dev/null 2>&1; then
    desktop-file-validate "${DESKTOP_DST}" || true
fi

echo "已安装: ${DESKTOP_DST}"
echo "下次登录桌面约 10 s 后自动启动；日志: /tmp/wave_autostart.log"
echo
echo "立即测试：   /home/ouc/catkin_ws/start_wave_livox.sh"
echo "查看日志：   tail -f /tmp/wave_autostart.log"
echo "卸载：       ${BASH_SOURCE[0]} --uninstall"

if systemctl is-enabled wave_autostart.service >/dev/null 2>&1; then
    echo
    echo "警告：systemd 服务 wave_autostart.service 仍处于启用状态，两者会重复启动。" >&2
    echo "      如改用桌面自启，请执行：sudo systemctl disable --now wave_autostart.service" >&2
fi
