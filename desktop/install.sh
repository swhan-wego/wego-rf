#!/bin/bash
# install.sh — Copy wego-rf desktop launchers to Ubuntu Desktop
#
# Usage:
#   cd ~/wego-rf/desktop && ./install.sh

set -e

REPO_DIR="$(cd "$(dirname "$0")/.." && pwd)"
DESKTOP_DIR="$HOME/Desktop"
APP_DIR="$HOME/.local/share/applications"

mkdir -p "$DESKTOP_DIR" "$APP_DIR"

LAUNCHERS=(
    wego-lora-gateway.desktop
    wego-lora-robot.desktop
    wego-lora-viewer.desktop
    wego-dongle-config.desktop
    wego-ble-survey.desktop
    wego-rf-test.desktop
    wego-http-server.desktop
)

echo "Installing desktop launchers from: $REPO_DIR"
echo ""

# Verify ROS 2 is available (for launchers that need it)
if [ ! -f /opt/ros/humble/setup.bash ]; then
    echo "[WARN] /opt/ros/humble/setup.bash not found."
    echo "       BLE Survey and LoRa Robot launchers need ROS 2 Humble."
fi

for f in "${LAUNCHERS[@]}"; do
    src="$REPO_DIR/desktop/$f"
    dst_desk="$DESKTOP_DIR/$f"
    dst_app="$APP_DIR/$f"

    # Replace placeholder path with actual repo path
    sed "s|~/wego-rf|$REPO_DIR|g" "$src" > "$dst_desk"
    sed "s|~/wego-rf|$REPO_DIR|g" "$src" > "$dst_app"

    chmod +x "$dst_desk"

    # Mark as trusted (GNOME)
    if command -v gio &>/dev/null; then
        gio set "$dst_desk" metadata::trusted true 2>/dev/null || true
    fi

    echo "  [OK] $f"
done

echo ""
echo "Done. Icons are on the Desktop."
echo "If icons show as plain text: right-click → 'Allow Launching'"
echo ""

# Install Python dependencies
echo "Installing Python dependencies..."
pip3 install --user pyserial pillow paho-mqtt PyQt5 2>/dev/null && echo "  [OK] pip packages" || echo "  [WARN] pip install failed - run manually"

# Install system libraries required by PyQt5 xcb platform plugin
echo "Installing system libraries (sudo required)..."
sudo apt-get install -y libxcb-xinerama0 2>/dev/null && echo "  [OK] libxcb-xinerama0" || echo "  [WARN] apt install failed - run: sudo apt install libxcb-xinerama0"
