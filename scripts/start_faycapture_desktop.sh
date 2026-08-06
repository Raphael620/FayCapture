#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
RUNTIME_DIR="${FAY_RUNTIME_DIR:-/tmp/fay-runtime}"
PIPELINE_CONFIG="${FAY_PIPELINE_CONFIG:-$ROOT_DIR/config/pipeline_rk3588.conf}"
mkdir -p "$RUNTIME_DIR"

# The production launcher owns an advisory lock, so an accidental double-click
# is harmless. Detach from the desktop shell and keep diagnostics in /tmp.
nohup "$ROOT_DIR/scripts/run_rk3588_pipeline.sh" \
    --pipeline-config "$PIPELINE_CONFIG" \
    >>"$RUNTIME_DIR/desktop-launch.log" 2>&1 </dev/null &

exit 0
