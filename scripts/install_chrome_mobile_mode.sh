#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
LOCAL_BIN="$HOME/.local/bin"
LOCAL_APPS="$HOME/.local/share/applications"
mkdir -p "$LOCAL_BIN" "$LOCAL_APPS"
install -m 0755 "$ROOT_DIR/scripts/chromium_mobile_wrapper.sh" "$LOCAL_BIN/chromium-mobile"

installed=0
for source in /usr/share/applications/chromium-browser.desktop \
              /usr/share/applications/org.chromium.Chromium.desktop; do
    [[ -r "$source" ]] || continue
    destination="$LOCAL_APPS/$(basename "$source")"
    if [[ -e "$destination" && ! -e "$destination.faycapture-backup" ]]; then
        cp "$destination" "$destination.faycapture-backup"
    fi
    cp "$source" "$destination"
    sed -E -i "s|^Exec=([^ ]*/)?chromium-browser|Exec=$LOCAL_BIN/chromium-mobile|" "$destination"
    chmod 0644 "$destination"
    installed=$((installed + 1))
done

if (( installed == 0 )); then
    echo "No Chromium desktop entry found" >&2
    exit 1
fi
update-desktop-database "$LOCAL_APPS" >/dev/null 2>&1 || true
echo "Chromium mobile-UA small-screen mode installed (scale=${FAY_CHROME_SCALE:-1.25})."
