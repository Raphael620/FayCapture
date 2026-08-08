#!/usr/bin/env bash
set -euo pipefail

# Touch-oriented viewport and a real Android Mobile User-Agent for the
# RK3588's portrait/small display. Keep the Chromium major version aligned
# with the installed browser so sites do not reject an obviously stale UA.
CHROMIUM_BINARY="${FAY_CHROMIUM_BINARY:-/usr/bin/chromium-browser}"
CHROMIUM_VERSION="$("$CHROMIUM_BINARY" --version 2>/dev/null || true)"
CHROMIUM_MAJOR="$(printf '%s\n' "$CHROMIUM_VERSION" |
    sed -nE 's/.* ([0-9]+)\..*/\1/p' | head -n 1)"
CHROMIUM_MAJOR="${CHROMIUM_MAJOR:-120}"
DEFAULT_MOBILE_UA="Mozilla/5.0 (Linux; Android 13; Pixel 7) AppleWebKit/537.36 (KHTML, like Gecko) Chrome/${CHROMIUM_MAJOR}.0.0.0 Mobile Safari/537.36"
MOBILE_UA="${FAY_CHROME_USER_AGENT:-$DEFAULT_MOBILE_UA}"

exec "$CHROMIUM_BINARY" \
    --password-store=basic \
    --user-agent="$MOBILE_UA" \
    --force-device-scale-factor="${FAY_CHROME_SCALE:-1.25}" \
    --touch-events=enabled \
    --top-chrome-touch-ui=enabled \
    --enable-features=OverlayScrollbar \
    "$@"
