#!/usr/bin/env python3
"""Validate a FayCapture session using only the Python standard library."""

from __future__ import annotations

import argparse
import csv
import json
import statistics
import struct
from pathlib import Path


FILE_HEADER = struct.Struct("<8sIIQ5Q")
IMU_RECORD = struct.Struct("<IHHQQQ6d")
IMU_MAGIC = 0x31554D49


def percentile(values: list[float], fraction: float) -> float:
    if not values:
        return 0.0
    ordered = sorted(values)
    index = min(len(ordered) - 1, round((len(ordered) - 1) * fraction))
    return ordered[index]


def read_csv(path: Path) -> list[dict[str, str]]:
    with path.open(newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def inspect_imu(path: Path) -> dict[str, float | int | str]:
    count = 0
    regressions = 0
    bad_magic = 0
    first_timestamp = 0
    last_timestamp = 0
    previous_timestamp = 0
    interval_sum = 0
    interval_min = 0
    interval_max = 0
    with path.open("rb") as stream:
        raw_header = stream.read(FILE_HEADER.size)
        if len(raw_header) != FILE_HEADER.size:
            raise ValueError("imu.bin has a truncated file header")
        magic, version, header_bytes, *_ = FILE_HEADER.unpack(raw_header)
        if magic != b"FAYIMU01" or version != 1 or header_bytes != FILE_HEADER.size:
            raise ValueError("imu.bin has an unsupported header")

        while True:
            raw_record = stream.read(IMU_RECORD.size)
            if not raw_record:
                break
            if len(raw_record) != IMU_RECORD.size:
                raise ValueError("imu.bin ends with a partial record")
            record = IMU_RECORD.unpack(raw_record)
            record_magic, version, record_bytes = record[:3]
            timestamp = record[4]
            if record_magic != IMU_MAGIC or version != 1 or record_bytes != IMU_RECORD.size:
                bad_magic += 1
            if count == 0:
                first_timestamp = timestamp
            else:
                interval = timestamp - previous_timestamp
                if interval < 0:
                    regressions += 1
                else:
                    interval_sum += interval
                    interval_min = interval if interval_min == 0 else min(interval_min, interval)
                    interval_max = max(interval_max, interval)
            previous_timestamp = timestamp
            last_timestamp = timestamp
            count += 1

    mean_interval = interval_sum / (count - 1) if count > 1 else 0.0
    return {
        "records": count,
        "first_timestamp_ns": first_timestamp,
        "last_timestamp_ns": last_timestamp,
        "mean_interval_ns": mean_interval,
        "min_interval_ns": interval_min,
        "max_interval_ns": interval_max,
        "rate_hz": 1e9 / mean_interval if mean_interval > 0 else 0.0,
        "timestamp_regressions": regressions,
        "invalid_records": bad_magic,
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("session", type=Path)
    args = parser.parse_args()
    session = args.session.resolve()

    manifest = json.loads((session / "session.json").read_text(encoding="utf-8"))
    frame_index = session / "frames.csv"
    if not frame_index.exists():
        frame_index = session / "video_frames.csv"
    frames = read_csv(frame_index)
    sync_rows = read_csv(session / "sync.csv")
    imu = inspect_imu(session / "imu.bin")

    frame_timestamps = [int(row["sensor_timestamp_ns"]) for row in frames]
    frame_intervals = [b - a for a, b in zip(frame_timestamps, frame_timestamps[1:])]
    frame_regressions = sum(interval < 0 for interval in frame_intervals)
    positive_frame_intervals = [interval for interval in frame_intervals if interval > 0]
    mean_frame_interval = statistics.fmean(positive_frame_intervals) if positive_frame_intervals else 0
    median_frame_interval = statistics.median(positive_frame_intervals) if positive_frame_intervals else 0
    timestamp_gap_intervals = [
        interval for interval in positive_frame_intervals
        if median_frame_interval and interval > median_frame_interval * 1.5
    ]
    estimated_missing_frames = sum(
        max(0, round(interval / median_frame_interval) - 1)
        for interval in timestamp_gap_intervals
    ) if median_frame_interval else 0
    sdk_sequences = [int(row["sdk_sequence"]) for row in frames]
    sdk_sequence_gaps = sum(
        max(0, current - previous - 1)
        for previous, current in zip(sdk_sequences, sdk_sequences[1:])
    )

    regular_sync = [row for row in sync_rows if int(row["previous_image_timestamp_ns"]) != 0]
    imu_per_frame = [int(row["imu_count"]) for row in regular_sync]
    nearest_delta_us = [abs(int(row["nearest_delta_ns"])) / 1000.0 for row in regular_sync]

    image_bytes = sum(int(row["data_bytes"]) for row in frames)
    sensor_duration = ((frame_timestamps[-1] - frame_timestamps[0]) / 1e9
                       if len(frame_timestamps) > 1 else 0.0)
    image_mib_per_second = image_bytes / (1024 * 1024) / sensor_duration if sensor_duration else 0.0

    print(f"session: {session}")
    print(
        f"state/sdk/mode: {manifest.get('state')} / {manifest.get('sdk_version')} / "
        f"{manifest.get('capture_mode', 'legacy')}"
    )
    if frames:
        first = frames[0]
        print(
            "image: "
            f"{len(frames)} frames, {first['width']}x{first['height']}x{first['channels']}, "
            f"{first['data_bytes']} bytes/frame"
        )
    print(
        "image timing: "
        f"{(1e9 / mean_frame_interval if mean_frame_interval else 0):.3f} fps, "
        f"dt min/mean/max="
        f"{(min(positive_frame_intervals) / 1e6 if positive_frame_intervals else 0):.3f}/"
        f"{(mean_frame_interval / 1e6 if mean_frame_interval else 0):.3f}/"
        f"{(max(positive_frame_intervals) / 1e6 if positive_frame_intervals else 0):.3f} ms, "
        f"regressions={frame_regressions}, sdk_gaps={sdk_sequence_gaps}, "
        f"timestamp_gap_events={len(timestamp_gap_intervals)}, "
        f"estimated_missing={estimated_missing_frames}"
    )
    print(
        "imu timing: "
        f"{imu['records']} records, {imu['rate_hz']:.3f} Hz, "
        f"dt min/mean/max={imu['min_interval_ns'] / 1e6:.3f}/"
        f"{imu['mean_interval_ns'] / 1e6:.3f}/{imu['max_interval_ns'] / 1e6:.3f} ms, "
        f"regressions={imu['timestamp_regressions']}, invalid={imu['invalid_records']}"
    )
    if regular_sync:
        print(
            "sync: "
            f"IMU/frame min/mean/max={min(imu_per_frame)}/"
            f"{statistics.fmean(imu_per_frame):.2f}/{max(imu_per_frame)}, "
            f"zero={sum(value == 0 for value in imu_per_frame)}, "
            f"nearest |dt| mean/p95/max={statistics.fmean(nearest_delta_us):.1f}/"
            f"{percentile(nearest_delta_us, 0.95):.1f}/{max(nearest_delta_us):.1f} us"
        )
    video_files = list(session.glob("stereo_*.mkv"))
    if video_files and sensor_duration:
        encoded_mib_per_second = video_files[0].stat().st_size / (1024 * 1024) / sensor_duration
        print(
            "storage: "
            f"encoded {encoded_mib_per_second:.2f} MiB/s, "
            f"about {encoded_mib_per_second * 3600 / 1024:.1f} GiB/hour; "
            f"raw source payload {image_mib_per_second:.2f} MiB/s"
        )
    else:
        print(
            "storage: "
            f"image payload {image_mib_per_second:.2f} MiB/s, "
            f"about {image_mib_per_second * 3600 / 1024:.1f} GiB/hour"
        )

    valid = (
        manifest.get("state") == "complete"
        and manifest.get("healthy") is True
        and len(frames) == manifest.get("images_written")
        and (manifest.get("video_frames_encoded", len(frames)) == len(frames))
        and len(sync_rows) == len(frames)
        and imu["records"] == manifest.get("imu_written")
        and frame_regressions == 0
        and imu["timestamp_regressions"] == 0
        and imu["invalid_records"] == 0
    )
    print(f"validation: {'PASS' if valid else 'FAIL'}")
    return 0 if valid else 1


if __name__ == "__main__":
    raise SystemExit(main())
