#!/usr/bin/env python3
"""Apply the upstream ORB-SLAM3 KB4 right-camera calibration fix.

The released Settings::readCamera2() reads Camera1.k1..k4 for a second
Kannala-Brandt camera.  This script changes only that four-line block and
refuses to touch a source tree whose expected upstream text is absent.
"""

import argparse
from pathlib import Path


OLD = '''            float k0 = readParameter<float>(fSettings,"Camera1.k1",found);
            float k1 = readParameter<float>(fSettings,"Camera1.k2",found);
            float k2 = readParameter<float>(fSettings,"Camera1.k3",found);
            float k3 = readParameter<float>(fSettings,"Camera1.k4",found);'''

NEW = '''            float k0 = readParameter<float>(fSettings,"Camera2.k1",found);
            float k1 = readParameter<float>(fSettings,"Camera2.k2",found);
            float k2 = readParameter<float>(fSettings,"Camera2.k3",found);
            float k3 = readParameter<float>(fSettings,"Camera2.k4",found);'''


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("orb_slam3_root", type=Path)
    args = parser.parse_args()
    source_path = args.orb_slam3_root / "src" / "Settings.cc"
    source = source_path.read_text(encoding="utf-8")
    marker = "    void Settings::readCamera2(cv::FileStorage &fSettings) {"
    if marker not in source:
        raise RuntimeError(f"readCamera2 function marker not found: {source_path}")
    prefix, camera2_source = source.split(marker, 1)
    if NEW in camera2_source:
        print(f"already patched: {source_path}")
        return
    if camera2_source.count(OLD) != 1:
        raise RuntimeError(f"expected KB4 Camera2 block not found exactly once: {source_path}")
    source_path.write_text(prefix + marker + camera2_source.replace(OLD, NEW, 1), encoding="utf-8")
    print(f"patched: {source_path}")


if __name__ == "__main__":
    main()
