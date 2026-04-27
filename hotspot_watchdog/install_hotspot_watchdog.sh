#!/usr/bin/env bash
set -euo pipefail

# install_hotspot_watchdog.sh
# Installs a NetworkManager hotspot watchdog (systemd service + timer).
#
# Usage:
#   sudo ./install_hotspot_watchdog.sh
#
# Optional env vars at install time (baked into unit):
#   HOTSPOT_CONN_NAME="MyHotspot"
#   HOTSPOT_CONN_NAMES="AP1,AP2,AP3"
#   WIFI_IFACE="wlan0"

SERVICE_NAME="wego-hotspot-watchdog.service"
TIMER_NAME="wego-hotspot-watchdog.timer"
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
WATCHDOG_SCRIPT="${SCRIPT_DIR}/hotspot_watchdog.sh"
SERVICE_FILE="/etc/systemd/system/${SERVICE_NAME}"
TIMER_FILE="/etc/systemd/system/${TIMER_NAME}"
HOTSPOT_CONN_NAME="${HOTSPOT_CONN_NAME:-}"
HOTSPOT_CONN_NAMES="${HOTSPOT_CONN_NAMES:-}"
WIFI_IFACE="${WIFI_IFACE:-}"

need_root() {
    if [[ "${EUID}" -ne 0 ]]; then
        echo "[ERROR] Run as root: sudo ./install_hotspot_watchdog.sh"
        exit 1
    fi
}

main() {
    need_root

    if [[ ! -f "${WATCHDOG_SCRIPT}" ]]; then
        echo "[ERROR] Not found: ${WATCHDOG_SCRIPT}"
        exit 1
    fi

    chmod +x "${WATCHDOG_SCRIPT}"

    cat > "${SERVICE_FILE}" <<EOF
[Unit]
Description=Wego hotspot watchdog
After=NetworkManager.service
Wants=NetworkManager.service

[Service]
Type=oneshot
Environment=HOTSPOT_CONN_NAME=${HOTSPOT_CONN_NAME}
Environment=HOTSPOT_CONN_NAMES=${HOTSPOT_CONN_NAMES}
Environment=WIFI_IFACE=${WIFI_IFACE}
ExecStart=${WATCHDOG_SCRIPT}
EOF

    cat > "${TIMER_FILE}" <<EOF
[Unit]
Description=Run Wego hotspot watchdog periodically

[Timer]
OnBootSec=20s
OnUnitActiveSec=20s
AccuracySec=5s
Persistent=true
Unit=${SERVICE_NAME}

[Install]
WantedBy=timers.target
EOF

    systemctl daemon-reload
    systemctl enable --now "${TIMER_NAME}"
    systemctl start "${SERVICE_NAME}"

    echo "[OK] installed: ${SERVICE_NAME} + ${TIMER_NAME}"
    systemctl --no-pager -l status "${TIMER_NAME}" | head -n 15
}

main "$@"
