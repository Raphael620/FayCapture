#!/usr/bin/env bash
set -euo pipefail

# Runtime-only settings recommended by the FaysSense FAQ for RK3588-class hosts.
# They are reset by reboot; this script deliberately does not install a service.
echo "Before: usbfs_memory_mb=$(cat /sys/module/usbcore/parameters/usbfs_memory_mb)"
echo "Before: dmc_governor=$(cat /sys/class/devfreq/dmc/governor)"

echo 2048 | sudo tee /sys/module/usbcore/parameters/usbfs_memory_mb >/dev/null
echo performance | sudo tee /sys/class/devfreq/dmc/governor >/dev/null

echo "After:  usbfs_memory_mb=$(cat /sys/module/usbcore/parameters/usbfs_memory_mb)"
echo "After:  dmc_governor=$(cat /sys/class/devfreq/dmc/governor)"

