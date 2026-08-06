#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DESKTOP_DIR="$(xdg-user-dir DESKTOP 2>/dev/null || true)"
if [[ -z "$DESKTOP_DIR" ]]; then DESKTOP_DIR="$HOME/Desktop"; fi
mkdir -p "$DESKTOP_DIR"

destination="$DESKTOP_DIR/FayCapture.desktop"
install -m 0755 "$ROOT_DIR/desktop/FayCapture.desktop" "$destination"
sed -i "s|^Exec=.*$|Exec=$ROOT_DIR/scripts/start_faycapture_desktop.sh|" "$destination"
if command -v gio >/dev/null 2>&1; then
    gio set "$destination" metadata::trusted true >/dev/null 2>&1 || true
fi
printf 'Installed FayCapture desktop launcher: %s\n' "$destination"
