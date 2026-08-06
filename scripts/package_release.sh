#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ARCH="$(uname -m)"
BUILD_DIR="${FAY_BUILD_DIR:-$ROOT_DIR/build-release/$ARCH}"
RELEASE_DIR="${FAY_RELEASE_DIR:-$ROOT_DIR/release}"

"$ROOT_DIR/scripts/build_release.sh"
mkdir -p "$RELEASE_DIR"
(cd "$BUILD_DIR" && cpack -G TGZ && cpack -G DEB)
find "$BUILD_DIR" -maxdepth 1 -type f \( -name 'faycapture-*.tar.gz' -o -name 'faycapture_*.deb' \) \
    -exec mv -f {} "$RELEASE_DIR/" \;
(cd "$RELEASE_DIR" && sha256sum faycapture-*.tar.gz faycapture_*.deb > SHA256SUMS.txt)
echo "Release packages: $RELEASE_DIR"
