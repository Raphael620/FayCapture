#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ARCH="$(uname -m)"
BUILD_DIR="${FAY_BUILD_DIR:-$ROOT_DIR/build-release/$ARCH}"
JOBS="${FAY_BUILD_JOBS:-$(nproc)}"

case "$ARCH" in
    aarch64|arm64)
        RKNN=ON
        PREBUILT_BASALT=ON
        GPIOD=ON
        ;;
    x86_64|amd64)
        RKNN=OFF
        PREBUILT_BASALT=OFF
        GPIOD=OFF
        if [[ ! -f "$ROOT_DIR/third_party/basalt/build/libbasalt_internal.a" ]]; then
            "$ROOT_DIR/scripts/build_basalt.sh"
        fi
        ;;
    *) echo "Unsupported architecture: $ARCH" >&2; exit 2 ;;
esac

cmake -S "$ROOT_DIR" -B "$BUILD_DIR" -G Ninja \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX=/opt/faycapture \
    -DFAY_ENABLE_BASALT=ON \
    -DFAY_ENABLE_RKNN="$RKNN" \
    -DFAY_ENABLE_GPIOD="$GPIOD" \
    -DFAY_USE_PREBUILT_BASALT="$PREBUILT_BASALT"
cmake --build "$BUILD_DIR" --parallel "$JOBS"
echo "FayCapture build: $BUILD_DIR"
