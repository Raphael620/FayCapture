#!/usr/bin/env bash
set -euo pipefail

# A touch-oriented viewport for the RK3588's portrait/small display. This is
# deliberately a display profile, not a mobile User-Agent override.
exec /usr/bin/chromium-browser \
    --force-device-scale-factor="${FAY_CHROME_SCALE:-1.25}" \
    --touch-events=enabled \
    --top-chrome-touch-ui=enabled \
    --enable-features=OverlayScrollbar \
    "$@"
