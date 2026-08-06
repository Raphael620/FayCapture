#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BASALT_ROOT="$ROOT_DIR/third_party/basalt"
BUILD_DIR="${FAY_BASALT_BUILD_DIR:-$BASALT_ROOT/build}"
JOBS="${FAY_BUILD_JOBS:-1}"

cmake -S "$BASALT_ROOT" -B "$BUILD_DIR" -G Ninja \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
    -DBASALT_BUILD_SHARED_LIBRARY_ONLY=ON \
    -DBASALT_INSTANTIATIONS_FLOAT=ON \
    -DBASALT_INSTANTIATIONS_DOUBLE=OFF \
    -DBASALT_BUILTIN_EIGEN=OFF \
    -DBASALT_BUILTIN_SOPHUS=ON \
    -DBASALT_BUILTIN_CEREAL=OFF
cmake --build "$BUILD_DIR" --target basalt_internal basalt --parallel "$JOBS"
echo "Basalt build: $BUILD_DIR/libbasalt_internal.a and $BUILD_DIR/libbasalt.so"
