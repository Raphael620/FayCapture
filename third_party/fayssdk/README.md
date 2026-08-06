# Minimal FaysSense VIKit runtime

This directory is the redistributable build subset used by FayCapture, extracted
from `FaysSense_VI_Kit_Release-v3.9.0`:

- `include/fays_atrak/`: public callback, calibration and data structure headers;
- `lib/<arch>/libfays_vikit.so`: camera/IMU SDK runtime;
- `lib/<arch>/libft602.so`: FT602 vendor transport runtime;
- `udev/51-ftd3xx.rules`: FTDI device permissions.

The stereo-depth engine, SDK examples, ROS packages and SDK OpenCV environment
are intentionally excluded. `libfays_vikit.so` depends on `libft602.so`, but it
does not embed it in the application executable. FayCapture installs both next
to its binaries and uses an `$ORIGIN`-relative ELF RUNPATH.

The vendor files retain their original proprietary status. Confirm FaysSense and
FTDI redistribution permission before publishing packages outside your licensed
deployment scope.
