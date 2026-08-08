#!/usr/bin/env bash
set -euo pipefail

sudo apt-get update
sudo apt-get install -y \
    build-essential cmake ninja-build pkg-config git \
    libopencv-dev libeigen3-dev libtbb-dev libfmt-dev libcereal-dev \
    ffmpeg v4l-utils python3

if [[ "$(uname -m)" == "aarch64" || "$(uname -m)" == "arm64" ]]; then
    sudo apt-get install -y gstreamer1.0-tools gpiod libgpiod-dev
fi
