#!/usr/bin/env python3
"""Extract one vertically stitched mono/BGR frame as top/bottom Netpbm images."""

from __future__ import annotations

import argparse
import csv
import struct
from pathlib import Path


IMAGE_HEADER = struct.Struct("<IHHQQQiiIIIhHIIQ")
IMAGE_MAGIC = 0x4D415246


def write_pgm(path: Path, width: int, height: int, step: int, pixels: bytes) -> None:
    with path.open("wb") as stream:
        stream.write(f"P5\n{width} {height}\n255\n".encode("ascii"))
        for row in range(height):
            start = row * step
            stream.write(pixels[start : start + width])


def write_ppm(path: Path, width: int, height: int, step: int, pixels: bytes) -> None:
    """Write SDK packed BGR8 as a portable RGB PPM without third-party packages."""
    with path.open("wb") as stream:
        stream.write(f"P6\n{width} {height}\n255\n".encode("ascii"))
        for row in range(height):
            start = row * step
            source = pixels[start : start + width * 3]
            rgb = bytearray(len(source))
            rgb[0::3] = source[2::3]
            rgb[1::3] = source[1::3]
            rgb[2::3] = source[0::3]
            stream.write(rgb)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("session", type=Path)
    parser.add_argument("--index", type=int, default=0, help="zero-based stream sequence")
    parser.add_argument("--output-dir", type=Path)
    args = parser.parse_args()

    session = args.session.resolve()
    output_dir = (args.output_dir or session / "extracted").resolve()
    with (session / "frames.csv").open(newline="", encoding="utf-8") as stream:
        row = next(
            (item for item in csv.DictReader(stream)
             if int(item["stream_sequence"]) == args.index),
            None,
        )
    if row is None:
        raise ValueError(f"frame {args.index} was not found")

    with (session / "stereo.bin").open("rb") as stream:
        stream.seek(int(row["file_offset"]))
        raw_header = stream.read(IMAGE_HEADER.size)
        if len(raw_header) != IMAGE_HEADER.size:
            raise ValueError("truncated image record header")
        header = IMAGE_HEADER.unpack(raw_header)
        magic, version, header_bytes = header[:3]
        width, height, channels = header[8:11]
        step, data_bytes = header[13:15]
        if magic != IMAGE_MAGIC or version != 1 or header_bytes != IMAGE_HEADER.size:
            raise ValueError("unsupported image record")
        if channels not in (1, 3) or height % 2 != 0:
            raise ValueError("extractor supports vertically stitched mono or packed BGR frames")
        payload = stream.read(data_bytes)
        if len(payload) != data_bytes:
            raise ValueError("truncated image payload")

    output_dir.mkdir(parents=True, exist_ok=True)
    eye_height = height // 2
    eye_bytes = step * eye_height
    extension = "pgm" if channels == 1 else "ppm"
    top_path = output_dir / f"frame_{args.index:06d}_top.{extension}"
    bottom_path = output_dir / f"frame_{args.index:06d}_bottom.{extension}"
    writer = write_pgm if channels == 1 else write_ppm
    writer(top_path, width, eye_height, step, payload[:eye_bytes])
    writer(bottom_path, width, eye_height, step, payload[eye_bytes:])
    print(f"wrote {top_path}")
    print(f"wrote {bottom_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
