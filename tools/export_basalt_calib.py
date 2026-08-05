#!/usr/bin/env python3
"""Convert the FaysSense/OpenCV calibration dump to Basalt's KB4 JSON format.

The SDK reports T_cam_imu (a point from IMU coordinates to camera coordinates).
Basalt serializes T_imu_cam, whose in-memory convention is T_i_c: camera -> IMU.
Therefore this utility deliberately inverts each supplied SDK transform.
"""

import argparse
import json
import math
import re
from pathlib import Path


def numbers(text: str):
    return [float(item) for item in re.findall(r"[-+]?(?:\d+\.\d*|\.\d+|\d+)(?:[eE][-+]?\d+)?", text)]


def yaml_data(source: str, key: str, expected: int):
    start = re.search(rf"^\s*{re.escape(key)}:\s*(?:!!opencv-matrix)?\s*$",
                      source, re.MULTILINE)
    if not start:
        raise ValueError(f"cannot find matrix '{key}'")
    # Matrix dumps use a short OpenCV block. Limit the search to its following
    # lines so a later matrix's `data:` field cannot be mistaken for this one.
    tail = "\n".join(source[start.end():].splitlines()[:8])
    match = re.search(r"^\s*data:\s*\[(.*?)\]", tail, re.MULTILINE | re.DOTALL)
    if not match:
        raise ValueError(f"cannot find matrix '{key}'")
    values = numbers(match.group(1))
    if len(values) != expected:
        raise ValueError(f"matrix '{key}' contains {len(values)} values; expected {expected}")
    return values


def yaml_scalar(source: str, key: str, default: float):
    match = re.search(rf"^\s*{re.escape(key)}:\s*([-+0-9.eE]+)", source, re.MULTILINE)
    return float(match.group(1)) if match else default


def inverse_rigid(row_major):
    rotation = [row_major[index:index + 3] for index in range(0, 12, 4)]
    translation = [row_major[3], row_major[7], row_major[11]]
    rt = [[rotation[col][row] for col in range(3)] for row in range(3)]
    inverse_translation = [-sum(rt[row][col] * translation[col] for col in range(3))
                           for row in range(3)]
    return rt, inverse_translation


def quaternion_from_rotation(r):
    trace = r[0][0] + r[1][1] + r[2][2]
    if trace > 0:
        scale = math.sqrt(trace + 1.0) * 2.0
        qw = 0.25 * scale
        qx = (r[2][1] - r[1][2]) / scale
        qy = (r[0][2] - r[2][0]) / scale
        qz = (r[1][0] - r[0][1]) / scale
    elif r[0][0] > r[1][1] and r[0][0] > r[2][2]:
        scale = math.sqrt(1.0 + r[0][0] - r[1][1] - r[2][2]) * 2.0
        qw = (r[2][1] - r[1][2]) / scale
        qx = 0.25 * scale
        qy = (r[0][1] + r[1][0]) / scale
        qz = (r[0][2] + r[2][0]) / scale
    elif r[1][1] > r[2][2]:
        scale = math.sqrt(1.0 + r[1][1] - r[0][0] - r[2][2]) * 2.0
        qw = (r[0][2] - r[2][0]) / scale
        qx = (r[0][1] + r[1][0]) / scale
        qy = 0.25 * scale
        qz = (r[1][2] + r[2][1]) / scale
    else:
        scale = math.sqrt(1.0 + r[2][2] - r[0][0] - r[1][1]) * 2.0
        qw = (r[1][0] - r[0][1]) / scale
        qx = (r[0][2] + r[2][0]) / scale
        qy = (r[1][2] + r[2][1]) / scale
        qz = 0.25 * scale
    return {"px": 0.0, "py": 0.0, "pz": 0.0, "qx": qx, "qy": qy, "qz": qz, "qw": qw}


def make_pose(matrix):
    rotation, translation = inverse_rigid(matrix)
    pose = quaternion_from_rotation(rotation)
    pose.update(px=translation[0], py=translation[1], pz=translation[2])
    return pose


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path, help="FaysSense calibration YAML")
    parser.add_argument("output", type=Path, help="Basalt calibration JSON")
    parser.add_argument("--camera-time-offset-s", type=float,
                        help="camera timestamp offset to IMU clock in seconds (default: mean of YAML camera offsets)")
    args = parser.parse_args()
    source = args.input.read_text(encoding="utf-8")
    width = int(yaml_scalar(source, "image_width", 640))
    height = int(yaml_scalar(source, "image_height", 400))
    left = yaml_data(source, "camera_matrix_left", 9)
    right = yaml_data(source, "camera_matrix_right", 9)
    left_dist = yaml_data(source, "distortion_coefficients_left", 4)
    right_dist = yaml_data(source, "distortion_coefficients_right", 4)
    # These two matrices in the committed factory dump map IMU -> camera.
    t_cam0_imu = yaml_data(source, "T_imu_cam0", 16)
    t_cam1_imu = yaml_data(source, "T_imu_cam1", 16)
    gyro_noise = yaml_scalar(source, "gyroscope_noise_density", 0.000806374)
    gyro_walk = yaml_scalar(source, "gyroscope_random_walk", 8.27197e-06)
    accel_noise = yaml_scalar(source, "accelerometer_noise_density", 0.00718758)
    accel_walk = yaml_scalar(source, "accelerometer_random_walk", 7.16249e-05)
    update_rate = yaml_scalar(source, "update_rate", 1035.0)
    camera_time_offset = args.camera_time_offset_s
    if camera_time_offset is None:
        offset0 = yaml_scalar(source, "timeshift_cam0_imu", math.nan)
        offset1 = yaml_scalar(source, "timeshift_cam1_imu", math.nan)
        if not math.isfinite(offset0) or not math.isfinite(offset1):
            raise ValueError("calibration has no camera/IMU time offsets; pass --camera-time-offset-s")
        camera_time_offset = (offset0 + offset1) * 0.5

    def intrinsics(matrix, distortion):
        return {"camera_type": "kb4", "intrinsics": {
            "fx": matrix[0], "fy": matrix[4], "cx": matrix[2], "cy": matrix[5],
            "k1": distortion[0], "k2": distortion[1], "k3": distortion[2], "k4": distortion[3]}}

    value = {
        "T_imu_cam": [make_pose(t_cam0_imu), make_pose(t_cam1_imu)],
        "intrinsics": [intrinsics(left, left_dist), intrinsics(right, right_dist)],
        "resolution": [[width, height], [width, height]],
        "calib_accel_bias": [0.0] * 9,
        "calib_gyro_bias": [0.0] * 12,
        "imu_update_rate": update_rate,
        "accel_noise_std": [accel_noise] * 3,
        "gyro_noise_std": [gyro_noise] * 3,
        "accel_bias_std": [accel_walk] * 3,
        "gyro_bias_std": [gyro_walk] * 3,
        "cam_time_offset_ns": round(camera_time_offset * 1_000_000_000),
        "vignette": []
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps({"value0": value}, indent=2) + "\n", encoding="utf-8")
    print(f"wrote {args.output}: KB4 {width}x{height}, camera->IMU extrinsics, "
          f"offset {value['cam_time_offset_ns']} ns")


if __name__ == "__main__":
    main()
