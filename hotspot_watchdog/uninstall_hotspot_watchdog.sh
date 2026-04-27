#!/usr/bin/env bash
set -euo pipefail

# uninstall_hotspot_watchdog.sh
# Removes hotspot watchdog service + timer.
#
# Usage:
#   sudo ./uninstall_hotspot_watchdog.sh

SERVICE_NAME="wego-hotspot-watchdog.service"
TIMER_NAME="wego-hotspot-watchdog.timer"
SERVICE_FILE="/etc/systemd/system/${SERVICE_NAME}"
TIMER_FILE="/etc/systemd/system/${TIMER_NAME}"

need_root() {
    if [[ "${EUID}" -ne 0 ]]; then
        echo "[ERROR] Run as root: sudo ./uninstall_hotspot_watchdog.sh"
        exit 1
    fi
}

main() {
    need_root

    systemctl disable --now "${TIMER_NAME}" >/dev/null 2>&1 || true
    systemctl stop "${SERVICE_NAME}" >/dev/null 2>&1 || true

    rm -f "${TIMER_FILE}"
    rm -f "${SERVICE_FILE}"

    systemctl daemon-reload

    echo "[OK] removed: ${SERVICE_NAME} + ${TIMER_NAME}"
}

main "$@"
