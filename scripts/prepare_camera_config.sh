#!/usr/bin/env bash
set -euo pipefail

if (( $# != 2 )); then
    echo "Usage: $0 SOURCE_YAML OUTPUT_YAML" >&2
    exit 2
fi

source_config="$1"
output_config="$2"
[[ -r "$source_config" ]] || { echo "Camera config not readable: $source_config" >&2; exit 1; }
mkdir -p "$(dirname "$output_config")"
cp "$source_config" "$output_config"

if ! command -v v4l2-ctl >/dev/null 2>&1; then
    echo "v4l2-ctl unavailable; keeping device nodes from $source_config" >&2
    exit 0
fi

mapfile -t video_nodes < <(
    v4l2-ctl --list-devices 2>/dev/null | awk '
        /FTDI Superspeed Video Bridge/ { in_ftdi=1; next }
        in_ftdi && /^[^[:space:]]/ { in_ftdi=0 }
        in_ftdi && /\/dev\/video[0-9]+/ {
            for (i=1; i<=NF; ++i) if ($i ~ /^\/dev\/video[0-9]+$/) print $i
        }
    '
)

if (( ${#video_nodes[@]} < 4 )); then
    echo "FTDI camera nodes not found; keeping device nodes from $source_config" >&2
    exit 0
fi

stereo_node="${video_nodes[0]}"
imu_node="${video_nodes[2]}"
sed -E -i \
    -e "s|^[[:space:]]*stereo_dev_port:.*$|stereo_dev_port: $stereo_node|" \
    -e "s|^[[:space:]]*imu_dev_port:.*$|imu_dev_port: $imu_node|" \
    "$output_config"
echo "Camera nodes: stereo=$stereo_node imu=$imu_node" >&2
