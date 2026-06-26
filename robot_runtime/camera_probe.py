#!/usr/bin/env python3
"""Probe local V4L2 cameras and save one frame per working device."""

from __future__ import annotations

import argparse
from pathlib import Path

import cv2


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--devices", type=int, nargs="*", default=list(range(8)))
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--warmup", type=int, default=10)
    parser.add_argument("--save-dir", type=Path, default=Path("captures"))
    return parser.parse_args()


def probe_device(index: int, width: int, height: int, warmup: int, save_dir: Path) -> bool:
    cap = cv2.VideoCapture(index, cv2.CAP_V4L2)
    if not cap.isOpened():
        print(f"/dev/video{index}: open failed")
        return False

    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)

    frame = None
    ok = False
    for _ in range(max(1, warmup)):
        ok, frame = cap.read()
    actual_width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    actual_height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    fps = cap.get(cv2.CAP_PROP_FPS)
    cap.release()

    if not ok or frame is None:
        print(f"/dev/video{index}: opened but no frame")
        return False

    save_dir.mkdir(parents=True, exist_ok=True)
    out = save_dir / f"video{index}_{actual_width}x{actual_height}.jpg"
    cv2.imwrite(str(out), frame)
    print(f"/dev/video{index}: OK {actual_width}x{actual_height} fps={fps:.1f} saved={out}")
    return True


def main() -> None:
    args = parse_args()
    any_ok = False
    for index in args.devices:
        any_ok = probe_device(index, args.width, args.height, args.warmup, args.save_dir) or any_ok
    if not any_ok:
        raise SystemExit("No camera produced a frame.")


if __name__ == "__main__":
    main()
