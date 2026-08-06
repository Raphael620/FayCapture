#!/usr/bin/env python3
"""Convert one FayCapture raw session to HumanEgo's per-frame document layout.

The converter intentionally uses only Python's standard library.  Video frames
are decoded by the system ffmpeg executable; no pip package is required.

Usage:
  python3 tools/convert_to_humanego.py [SESSION_DIR] --output OUTPUT_DIR

When SESSION_DIR is omitted, the newest complete-looking session in the current
directory is selected.  The output is a generated HumanEgo-compatible
``preprocess/all_data/00000/`` sequence; HumanEgo's later model preprocessing is
not run here.
"""

import argparse
import bisect
import csv
import json
import math
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path


def fail(message):
    raise RuntimeError(message)


def read_json(path):
    with path.open("r", encoding="utf-8") as stream:
        return json.load(stream)


def read_csv_rows(path):
    with path.open("r", encoding="utf-8", newline="") as stream:
        return list(csv.DictReader(stream))


def number(row, key, default=0.0):
    try:
        return float(row.get(key, default))
    except (TypeError, ValueError):
        return float(default)


def integer(row, key, default=0):
    try:
        return int(float(row.get(key, default)))
    except (TypeError, ValueError):
        return int(default)


def identity():
    return [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]]


def mat_mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)]
            for i in range(4)]


def mat_inverse_rigid(t):
    r = [[t[i][j] for j in range(3)] for i in range(3)]
    p = [t[i][3] for i in range(3)]
    rt = [[r[j][i] for j in range(3)] for i in range(3)]
    out = identity()
    for i in range(3):
        for j in range(3):
            out[i][j] = rt[i][j]
        out[i][3] = -sum(rt[i][j] * p[j] for j in range(3))
    return out


def mat_vec(t, p):
    return [sum(t[i][j] * p[j] for j in range(3)) + t[i][3] for i in range(3)]


def mat_rot_vec(t, p):
    return [sum(t[i][j] * p[j] for j in range(3)) for i in range(3)]


def normalize(v):
    length = math.sqrt(sum(x * x for x in v))
    return [x / length for x in v] if length > 1.0e-9 else None


def sub(a, b):
    return [a[i] - b[i] for i in range(3)]


def add(a, b):
    return [a[i] + b[i] for i in range(3)]


def scale(v, s):
    return [x * s for x in v]


def dot(a, b):
    return sum(a[i] * b[i] for i in range(3))


def cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0]]


def quat_to_rot(qx, qy, qz, qw):
    n = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if n < 1.0e-12:
        return [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    qx, qy, qz, qw = qx / n, qy / n, qz / n, qw / n
    return [[1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw),
             2 * (qx * qz + qy * qw)],
            [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz),
             2 * (qy * qz - qx * qw)],
            [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw),
             1 - 2 * (qx * qx + qy * qy)]]


def make_transform(rotation, translation):
    out = identity()
    for i in range(3):
        for j in range(3):
            out[i][j] = rotation[i][j]
        out[i][3] = translation[i]
    return out


def rpy_degrees(rotation):
    pitch = math.asin(max(-1.0, min(1.0, -rotation[2][0])))
    roll = math.atan2(rotation[2][1], rotation[2][2])
    yaw = math.atan2(rotation[1][0], rotation[0][0])
    return [math.degrees(roll), math.degrees(pitch), math.degrees(yaw)]


def nearest(rows, timestamps, timestamp):
    if not rows:
        return None
    index = bisect.bisect_left(timestamps, timestamp)
    candidates = []
    if index < len(rows):
        candidates.append(rows[index])
    if index:
        candidates.append(rows[index - 1])
    return min(candidates, key=lambda row: abs(int(row["_ts"]) - timestamp))


def load_vio(path):
    result = []
    if not path.is_file():
        return result
    with path.open("r", encoding="utf-8") as stream:
        for line in stream:
            if not line.strip() or line.lstrip().startswith("#") or line.startswith("timestamp_ns"):
                continue
            fields = line.strip().split(",")
            if len(fields) < 8:
                continue
            try:
                ts = int(fields[0])
                values = [float(value) for value in fields[1:8]]
            except ValueError:
                continue
            result.append({"_ts": ts, "pose": make_transform(
                quat_to_rot(values[3], values[4], values[5], values[6]), values[:3])})
    result.sort(key=lambda row: row["_ts"])
    return result


def load_imu(path):
    result = []
    if not path.is_file():
        return result
    for row in read_csv_rows(path):
        try:
            ts = int(float(row.get("sensor_timestamp_ns", 0)))
            if ts:
                row["_ts"] = ts
                result.append(row)
        except (TypeError, ValueError):
            continue
    result.sort(key=lambda row: row["_ts"])
    return result


def load_hands(path):
    result = []
    if not path.is_file():
        return result
    with path.open("r", encoding="utf-8") as stream:
        for line in stream:
            try:
                item = json.loads(line)
                ts = int(item.get("image_timestamp_ns", 0))
                if ts:
                    item["_ts"] = ts
                    result.append(item)
            except (ValueError, TypeError, json.JSONDecodeError):
                continue
    result.sort(key=lambda row: row["_ts"])
    return result


def choose_session(argument):
    if argument:
        path = Path(argument).expanduser().resolve()
        if not path.is_dir():
            fail("session directory does not exist: " + str(path))
        return path
    candidates = [path for path in Path.cwd().iterdir() if path.is_dir()]
    candidates.sort(key=lambda path: path.stat().st_mtime, reverse=True)
    for path in candidates:
        required = ("session.json", "video_frames.csv", "imu.csv", "sensor_metadata.json")
        if all((path / name).is_file() for name in required) and \
                ((path / "stereo_h265.mkv").is_file() or (path / "stereo_ffv1.mkv").is_file()):
            return path
    fail("no complete-looking FayCapture session found in current directory")


def camera_metadata(session, frame_width, frame_height):
    metadata_path = session / "sensor_metadata.json"
    if not metadata_path.is_file():
        fail("missing sensor_metadata.json; recording must include SDK calibration")
    metadata = read_json(metadata_path)
    cameras = metadata.get("camera_chain", {}).get("cameras", [])
    if not cameras:
        fail("sensor_metadata.json contains no camera chain")
    camera = cameras[0]
    intrinsics = camera.get("intrinsics", {})
    source_width = float(intrinsics.get("width", frame_width))
    source_height = float(intrinsics.get("height", frame_height))
    sx = frame_width / source_width if source_width else 1.0
    sy = frame_height / source_height if source_height else 1.0
    k = [[float(intrinsics.get("fx", 1.0)) * sx, 0.0, float(intrinsics.get("cx", 0.0)) * sx],
         [0.0, float(intrinsics.get("fy", 1.0)) * sy, float(intrinsics.get("cy", 0.0)) * sy],
         [0.0, 0.0, 1.0]]
    ext = camera.get("T_camera_from_imu", {})
    rotation_values = ext.get("rotation_row_major", [])
    translation = [float(v) for v in ext.get("translation_m", [0.0, 0.0, 0.0])]
    if len(rotation_values) != 9:
        rotation_values = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    rotation = [rotation_values[0:3], rotation_values[3:6], rotation_values[6:9]]
    c2d = mat_inverse_rigid(make_transform(rotation, translation))
    return metadata, camera, k, c2d, make_transform(rotation, translation)


def make_hand_pose(points):
    if len(points) < 21 or any(point is None or len(point) < 3 for point in points[:21]):
        return None
    points = [[float(v) for v in point[:3]] for point in points[:21]]
    wrist = points[0]
    x = normalize(sub(points[8], points[6]))
    if x is None:
        return None
    y0 = sub(points[9], wrist)
    y = normalize(sub(y0, scale(x, dot(y0, x))))
    if y is None:
        return None
    z = normalize(cross(x, y))
    if z is None:
        return None
    y = normalize(cross(z, x)) or y
    midpoint = scale(add(points[4], points[8]), 0.5)
    return make_transform([x, y, z], midpoint)


def convert(args):
    session = choose_session(args.session)
    manifest = read_json(session / "session.json") if (session / "session.json").is_file() else {}
    video_name = manifest.get("video_file", "")
    if not video_name or not (session / video_name).is_file():
        for candidate in ("stereo_h265.mkv", "stereo_ffv1.mkv"):
            if (session / candidate).is_file():
                video_name = candidate
                break
    video = session / video_name if video_name else None
    frame_index_path = session / "video_frames.csv"
    if video is None or not video.is_file():
        fail("missing supported video container (stereo_h265.mkv or stereo_ffv1.mkv)")
    if not frame_index_path.is_file():
        fail("missing video_frames.csv")
    if not (session / "imu.csv").is_file():
        fail("missing imu.csv")
    frame_rows = read_csv_rows(frame_index_path)
    if not frame_rows:
        fail("video_frames.csv has no frames")

    output = Path(args.output).expanduser().resolve() if args.output else session / "humanego"
    all_data = output / "preprocess" / "all_data"
    all_data.mkdir(parents=True, exist_ok=True)
    temp_dir = Path(tempfile.mkdtemp(prefix="fay_humanego_"))
    try:
        pattern = str(temp_dir / "%08d.png")
        filter_name = "crop=iw:ih/2:0:0" if args.camera == "left" else "crop=iw:ih/2:0:ih/2"
        command = ["ffmpeg", "-hide_banner", "-loglevel", "error", "-y", "-i", str(video),
                   "-vf", filter_name, "-vsync", "0", pattern]
        try:
            subprocess.run(command, check=True)
        except FileNotFoundError:
            fail("ffmpeg is not installed or not in PATH")
        except subprocess.CalledProcessError as exc:
            fail("ffmpeg failed while extracting frames (exit %d)" % exc.returncode)

        image_paths = sorted(temp_dir.glob("*.png"))
        if not image_paths:
            fail("ffmpeg produced no image frames")
        count = min(len(image_paths), len(frame_rows))
        if args.max_frames > 0:
            count = min(count, args.max_frames)
        frame_rows = frame_rows[:count]
        first_image = image_paths[0]
        # ffmpeg output is always a PNG, so dimensions can be obtained without
        # Pillow/OpenCV by using ffprobe only for the first frame.
        try:
            probe = subprocess.run(["ffprobe", "-v", "error", "-select_streams", "v:0",
                                    "-show_entries", "stream=width,height", "-of",
                                    "csv=p=0:s=x", str(first_image)], check=True,
                                   capture_output=True, text=True)
            width, height = [int(value) for value in probe.stdout.strip().split("x")]
        except (FileNotFoundError, subprocess.CalledProcessError, ValueError):
            fail("ffprobe is required to inspect extracted frame dimensions")

        metadata, camera, k, c2d, t_cam_from_imu = camera_metadata(session, width, height)
        vio = load_vio(session / "vio.csv")
        imu = load_imu(session / "imu.csv")
        hands = load_hands(session / "hands.jsonl")
        vio_ts = [row["_ts"] for row in vio]
        imu_ts = [row["_ts"] for row in imu]
        hand_ts = [row["_ts"] for row in hands]
        if not vio:
            print("warning: vio.csv missing/empty; camera poses will use identity", file=sys.stderr)
        if not hands:
            print("warning: hands.jsonl missing/empty; hand entities will be empty", file=sys.stderr)

        fps = 25.0
        if count > 1:
            first_ts = integer(frame_rows[0], "sensor_timestamp_ns")
            last_ts = integer(frame_rows[-1], "sensor_timestamp_ns")
            if last_ts > first_ts:
                fps = (count - 1) * 1.0e9 / (last_ts - first_ts)
        first_pose = None
        stats = {"session": str(session), "video": video_name, "frames": 0,
                 "hands_frames": 0, "vio_frames": 0, "imu_frames": 0, "camera": args.camera}

        for index, (row, image_path) in enumerate(zip(frame_rows, image_paths[:count])):
            frame_dir = all_data / ("%06d" % index)
            frame_dir.mkdir(parents=True, exist_ok=True)
            rgb_name = "rgb.png"
            destination = frame_dir / rgb_name
            shutil.copyfile(image_path, destination)
            ts = integer(row, "sensor_timestamp_ns")
            vio_row = nearest(vio, vio_ts, ts)
            if vio_row is not None:
                t_w_i = vio_row["pose"]
                stats["vio_frames"] += 1
            else:
                t_w_i = identity()
            t_w_c = mat_mul(t_w_i, c2d)
            imu_row = nearest(imu, imu_ts, ts)
            if imu_row is not None:
                stats["imu_frames"] += 1
            if first_pose is None:
                first_pose = t_w_c
            pose_delta = mat_mul(mat_inverse_rigid(first_pose), t_w_c)
            camera_json = {
                "idx": index, "ts": ts, "fov": 0.0, "h": height, "w": width,
                "k": k, "d": camera.get("intrinsics", {}).get("distortion", []),
                "c2w": t_w_c, "c2d": c2d, "d2w": t_w_i,
                "rgb_path": "preprocess/all_data/%06d/rgb.png" % index,
                "fps": fps, "image_space": "source_fisheye"
            }
            (frame_dir / "aria_cam_rgb.json").write_text(
                json.dumps(camera_json, indent=2), encoding="utf-8")

            hand_row = nearest(hands, hand_ts, ts)
            hand_entries = {}
            image_hands = {"left": [], "right": []}
            if hand_row is not None and abs(int(hand_row["_ts"]) - ts) <= 120_000_000:
                for item in hand_row.get("hands", []):
                    side = str(item.get("handedness", item.get("model_handedness", ""))).lower()
                    side = "right" if side == "right" else "left"
                    points = item.get("landmarks", [])
                    pose_c = make_hand_pose(points)
                    if pose_c is None:
                        continue
                    pose_w = mat_mul(t_w_c, pose_c)
                    points_w = [mat_vec(t_w_c, point) for point in points if point is not None]
                    if len(points_w) != 21:
                        continue
                    grasp = 0.0
                    if len(points) >= 9 and points[4] is not None and points[8] is not None:
                        grasp = 1.0 if math.sqrt(sum((points[4][i] - points[8][i]) ** 2 for i in range(3))) < 0.045 else 0.0
                    confidence = float(item.get("confidence", 0.0))
                    hand_entries[side] = {
                        "d2c": t_cam_from_imu, "c2w": t_w_c,
                        "is_right": side == "right", "confidence": confidence,
                        "wrist_pose": pose_w, "palm_pose": pose_w,
                        "kpts_3d": points_w, "kpts_2d": [], "grasp_state": grasp,
                        "midpoint_pose_raw_world": pose_w,
                        "midpoint_pose_opt_world": pose_w,
                        "midpoint_translation_raw_world": [pose_w[i][3] for i in range(3)],
                        "midpoint_translation_opt_world": [pose_w[i][3] for i in range(3)],
                        "midpoint_orientation_raw_world": [pose_w[i][:3] for i in range(3)],
                        "midpoint_orientation_opt_world": [pose_w[i][:3] for i in range(3)],
                        "wrist_pose_raw_world": pose_w, "wrist_pose_opt_world": pose_w,
                        "index_translation_raw_world": mat_vec(t_w_c, points[8]),
                        "index_translation_opt_world": mat_vec(t_w_c, points[8]),
                        "thumb_translation_raw_world": mat_vec(t_w_c, points[4]),
                        "thumb_translation_opt_world": mat_vec(t_w_c, points[4]),
                    }
                    image_hands[side].append({"landmarks": [point[:2] if point else None for point in points],
                                              "confidence": confidence})
                if hand_entries:
                    stats["hands_frames"] += 1
            hands_json = {"idx": index, "ts": ts,
                          "hand_r": hand_entries.get("right"), "hand_l": hand_entries.get("left")}
            (frame_dir / "aria_hands.json").write_text(json.dumps(hands_json, indent=2), encoding="utf-8")

            rpy = rpy_degrees([[t_w_c[i][j] for j in range(3)] for i in range(3)])
            delta_rpy = rpy_degrees([[pose_delta[i][j] for j in range(3)] for i in range(3)])
            slam_json = {"idx": index, "ts": ts, "c2w": t_w_c,
                         "t_world": [t_w_c[i][3] for i in range(3)], "rpy_deg": rpy,
                         "delta_t_world": [pose_delta[i][3] for i in range(3)], "delta_rpy_deg": delta_rpy,
                         "linear_speed_mps": 0.0, "angular_speed_rps": 0.0,
                         "yaw_unwrapped_deg": rpy[2]}
            if imu_row is not None:
                slam_json["imu"] = {
                    "timestamp_ns": int(imu_row["_ts"]),
                    "stream_sequence": integer(imu_row, "stream_sequence"),
                    "gyro": [number(imu_row, key) for key in ("gx", "gy", "gz")],
                    "accel": [number(imu_row, key) for key in ("ax", "ay", "az")],
                }
            (frame_dir / "aria_slam.json").write_text(json.dumps(slam_json, indent=2), encoding="utf-8")
            (frame_dir / "aria_phases.json").write_text(
                json.dumps({"idx": index, "ts": ts, "mode": 2, "phase": "Manipulation"}, indent=2),
                encoding="utf-8")
            entities = {"hands": {side: {"T_hand_to_world": entry["midpoint_pose_opt_world"],
                                           "grasp": entry["grasp_state"]}
                                   for side, entry in hand_entries.items()}}
            training = {
                "metadata": {"idx": index, "ts": ts, "w": width, "h": height,
                             "fps": fps, "k": k, "c2w": t_w_c,
                             "camera_model": "fisheye_source", "is_finished": 0.0,
                             "world_transforms": {"cam0": t_w_c}},
                "obs": {"rgb_path": "preprocess/all_data/%06d/rgb.png" % index,
                        "mask_arm_path": None, "mask_obj_path": None},
                "entities": entities
            }
            (frame_dir / "training_data.json").write_text(json.dumps(training, indent=2), encoding="utf-8")
            stats["frames"] += 1

        shutil.copyfile(session / "imu.csv", output / "source_imu.csv")
        (output / "preprocess" / "aria_cam_rgb_config.json").write_text(
            json.dumps({"total_frames": count, "fps": fps, "first_ts": integer(frame_rows[0], "sensor_timestamp_ns"),
                        "h": height, "w": width, "k": k,
                        "d": camera.get("intrinsics", {}).get("distortion", []),
                        "c2d": c2d, "image_space": "source_fisheye"}, indent=2), encoding="utf-8")
        summary = {"format": "HumanEgo per-frame documents", "source_session": str(session),
                   "source_video": video_name, "camera": args.camera,
                   "source_image_space": "source_fisheye", "stats": stats,
                   "notes": ["VIO and nearest IMU samples are matched by sensor timestamp.",
                              "Hand landmarks are direct stereo points in camera0 and transformed with VIO c2w.",
                              "No HumanEgo model preprocessing was run."]}
        (output / "conversion_manifest.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
        print("converted %d frames to %s" % (stats["frames"], output))
        print("vio matches: %d, hand frames: %d" % (stats["vio_frames"], stats["hands_frames"]))
    finally:
        shutil.rmtree(temp_dir, ignore_errors=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", nargs="?", help="FayCapture session directory")
    parser.add_argument("--output", help="HumanEgo output directory (default: SESSION/humanego)")
    parser.add_argument("--camera", choices=("left", "right"), default="left")
    parser.add_argument("--max-frames", type=int, default=0)
    args = parser.parse_args()
    try:
        convert(args)
    except RuntimeError as exc:
        print("convert_to_humanego: error: " + str(exc), file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
