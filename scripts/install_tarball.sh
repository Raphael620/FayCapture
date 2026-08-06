#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
sudo ln -sfn "$ROOT_DIR/scripts/run_pipeline.sh" /usr/local/bin/faycapture
sudo install -m 0644 "$ROOT_DIR/desktop/FayCapture.desktop" \
    /usr/share/applications/faycapture.desktop
sudo sed -i "s|^Exec=.*$|Exec=$ROOT_DIR/scripts/start_faycapture_desktop.sh|" \
    /usr/share/applications/faycapture.desktop
sudo install -m 0644 "$ROOT_DIR/share/faycapture/udev/51-ftd3xx.rules" \
    /etc/udev/rules.d/51-faycapture-ftd3xx.rules
sudo udevadm control --reload-rules
sudo udevadm trigger
echo "FayCapture installed from: $ROOT_DIR"
