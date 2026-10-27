#!/usr/bin/env python3
"""Record a fixed X11 screen region to an MP4 file.

This is used to capture a 30-second RViz comparison clip for each method run.
"""

import argparse
import os
import time

import cv2
import numpy as np
from mss import mss


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Record a screen region to mp4")
    p.add_argument("--output", required=True, help="Output mp4 path")
    p.add_argument("--duration", type=float, default=30.0, help="Duration seconds")
    p.add_argument("--fps", type=float, default=20.0, help="Capture fps")
    p.add_argument("--x", type=int, default=120, help="Top-left X")
    p.add_argument("--y", type=int, default=40, help="Top-left Y")
    p.add_argument("--width", type=int, default=1600, help="Capture width")
    p.add_argument("--height", type=int, default=980, help="Capture height")
    return p.parse_args()


def main() -> int:
    args = parse_args()

    if args.duration <= 0.0:
        raise SystemExit("duration must be > 0")
    if args.fps <= 0.0:
        raise SystemExit("fps must be > 0")
    if args.width <= 0 or args.height <= 0:
        raise SystemExit("width/height must be > 0")

    out_dir = os.path.dirname(os.path.abspath(args.output))
    if out_dir:
        os.makedirs(out_dir, exist_ok=True)

    fourcc = cv2.VideoWriter_fourcc(*"mp4v")
    writer = cv2.VideoWriter(args.output, fourcc, float(args.fps), (int(args.width), int(args.height)))
    if not writer.isOpened():
        raise SystemExit(f"failed to open video writer: {args.output}")

    region = {
        "left": int(args.x),
        "top": int(args.y),
        "width": int(args.width),
        "height": int(args.height),
    }

    frame_interval = 1.0 / float(args.fps)
    end_time = time.time() + float(args.duration)
    next_tick = time.time()
    frames = 0

    with mss() as sct:
        while time.time() < end_time:
            img = np.asarray(sct.grab(region), dtype=np.uint8)
            frame_bgr = img[:, :, :3]
            writer.write(frame_bgr)
            frames += 1

            next_tick += frame_interval
            sleep_sec = next_tick - time.time()
            if sleep_sec > 0:
                time.sleep(sleep_sec)

    writer.release()
    print(f"saved={args.output}")
    print(f"frames={frames}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
