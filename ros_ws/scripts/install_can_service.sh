#!/usr/bin/env bash
# Install setup_can.sh as a systemd service so can0 is configured at boot.

set -euo pipefail

start_now=true
case "${1:-}" in
    --enable-only) start_now=false; shift ;;
    -h|--help)
        echo 'Usage: sudo bash scripts/install_can_service.sh [--enable-only]'
        exit 0
        ;;
esac
if (( $# != 0 )); then
    echo 'Usage: sudo bash scripts/install_can_service.sh [--enable-only]' >&2
    exit 2
fi

if [[ "${EUID}" -ne 0 ]]; then
    echo "请使用 sudo 运行：sudo ./scripts/install_can_service.sh" >&2
    exit 1
fi

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
CAN_SERVICE=masc-chassis-can.service
EXISTING_CAN_SERVICE=masc-can-can0.service
SERVICE_SOURCE="${WORKSPACE_DIR}/systemd/masc-chassis-can.service"
SERVICE_TARGET="/etc/systemd/system/${CAN_SERVICE}"
SETUP_TARGET="/usr/local/lib/masc-chassis/setup_can.sh"

if systemctl is-enabled --quiet "$EXISTING_CAN_SERVICE" || systemctl is-active --quiet "$EXISTING_CAN_SERVICE"; then
    if systemctl is-active --quiet "$CAN_SERVICE"; then
        echo "两个 CAN 服务已经同时运行。请在底盘停稳后整理服务，再重新安装。" >&2
        exit 1
    fi
    if systemctl is-enabled --quiet "$CAN_SERVICE"; then
        systemctl disable "$CAN_SERVICE"
    fi
    CAN_SERVICE="$EXISTING_CAN_SERVICE"
    echo "沿用已配置的 CAN 服务 $CAN_SERVICE。"
else
    install -D -m 0755 "${SCRIPT_DIR}/setup_can.sh" "${SETUP_TARGET}"
    install -D -m 0644 "${SERVICE_SOURCE}" "${SERVICE_TARGET}"
    systemctl daemon-reload
fi

systemctl enable "$CAN_SERVICE"
echo "已启用 CAN 开机服务 $CAN_SERVICE。"
if "$start_now"; then
    systemctl start "$CAN_SERVICE"
    systemctl --no-pager --full status "$CAN_SERVICE"
fi
