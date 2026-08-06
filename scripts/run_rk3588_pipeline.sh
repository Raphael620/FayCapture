#!/usr/bin/env bash
set -euo pipefail

# Compatibility entry point retained for existing RK3588 deployments.
ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
exec "$ROOT_DIR/scripts/run_pipeline.sh" "$@"
