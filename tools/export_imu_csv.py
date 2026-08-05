#!/usr/bin/env python3
"""Stream imu.bin to a conventional CSV file without loading it into memory."""

from __future__ import annotations

import argparse
import csv
import struct
from pathlib import Path


FILE_HEADER = struct.Struct("<8sIIQ5Q")
IMU_RECORD = struct.Struct("<IHHQQQ6d")
IMU_MAGIC = 0x31554D49


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("session", type=Path)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()

    session = args.session.resolve()
    output = args.output or (session / "imu.csv")
    count = 0
    with (session / "imu.bin").open("rb") as source, output.open(
        "w", newline="", encoding="utf-8"
    ) as destination:
        header = source.read(FILE_HEADER.size)
        if len(header) != FILE_HEADER.size:
            raise ValueError("truncated imu.bin header")
        magic, version, header_bytes, *_ = FILE_HEADER.unpack(header)
        if magic != b"FAYIMU01" or version != 1 or header_bytes != FILE_HEADER.size:
            raise ValueError("unsupported imu.bin header")

        writer = csv.writer(destination)
        writer.writerow(
            [
                "stream_sequence",
                "sensor_timestamp_ns",
                "host_monotonic_ns",
                "gyro_x",
                "gyro_y",
                "gyro_z",
                "acc_x",
                "acc_y",
                "acc_z",
            ]
        )
        while True:
            raw = source.read(IMU_RECORD.size)
            if not raw:
                break
            if len(raw) != IMU_RECORD.size:
                raise ValueError("imu.bin ends with a partial record")
            record = IMU_RECORD.unpack(raw)
            if record[0] != IMU_MAGIC or record[1] != 1 or record[2] != IMU_RECORD.size:
                raise ValueError(f"invalid IMU record at index {count}")
            writer.writerow([record[3], record[4], record[5], *record[6:]])
            count += 1

    print(f"exported {count} IMU records to {output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

