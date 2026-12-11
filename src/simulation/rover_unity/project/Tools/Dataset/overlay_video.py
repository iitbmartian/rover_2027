#!/usr/bin/env python3
"""
A side-by-side video for checking X2 runs by eye: the Unity frame with its boxes
on the left, the X2 frame it was paired with (by align_x2.py) with the same
boxes on the right.

    python3 overlay_video.py <root>/<traj> <run> [--fps 8]

Every saved X2 frame is shown, accepted or not, with every Unity box of the
paired source frame (boxes under --min-px are skipped). The header shows the
source frame, the scene similarity and whether align_x2 accepted the frame. A
box on the right that sits on empty ground or on an invented rock is exactly
what this video exists to catch.

Writes <traj>/x2/<run>/overlay.mp4, overlay.webm and overlay_frames/*.jpg (needs ffmpeg).
"""

import argparse
import csv
import shutil
import subprocess
import sys
from collections import defaultdict
from pathlib import Path

import cv2
import numpy as np

COLOURS = {"aruco": (0, 200, 255), "hammer": (60, 220, 60), "mallet": (255, 120, 40)}  # BGR


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("traj", type=Path)
    ap.add_argument("run")
    ap.add_argument("--fps", type=float, default=8)
    ap.add_argument("--min-px", type=int, default=8)
    ap.add_argument("--width", type=int, default=1600, help="output video width")
    ap.add_argument(
        "--accepted-only",
        action="store_true",
        help="only the frames align_x2 accepted (what the dataset gets) -> overlay_accepted.mp4",
    )
    a = ap.parse_args()

    run = a.traj / "x2" / a.run
    if not (run / "align.csv").exists():
        sys.exit(f"run align_x2.py on {a.traj} first")
    if not shutil.which("ffmpeg"):
        sys.exit("ffmpeg not found")

    boxes = defaultdict(list)
    with open(a.traj / "unity" / "boxes.csv", newline="") as f:
        for b in csv.DictReader(f):
            boxes[int(b["frame"])].append(b)
    with open(run / "align.csv", newline="") as f:
        rows = list(csv.DictReader(f))
    if a.accepted_only:
        rows = [r for r in rows if r["accepted"] == "1"]
        if not rows:
            sys.exit("no accepted frames")

    half = a.width // 2
    name = "overlay_accepted" if a.accepted_only else "overlay"
    # The jpgs go on the LAPTOP disk: thousands of small files on the exFAT stick
    # took ~10 min to flush on eject (2026-11-25). Only the two videos go on the stick.
    tmp = Path.home() / "x2_overlays" / a.traj.name / a.run / f"{name}_frames"
    if tmp.exists():
        shutil.rmtree(tmp)
    tmp.mkdir(parents=True)
    if True:
        for n, r in enumerate(rows):
            s = int(r["src_frame"])
            src = cv2.imread(str(a.traj / "unity" / "rgb" / f"{s:06d}.jpg"))
            out = cv2.imread(str(run / "rgb" / r["image"]))
            sh, sw = src.shape[:2]
            oh, ow = out.shape[:2]
            for b in boxes.get(s, []):
                x0, y0, x1, y1 = (int(b[k]) for k in ("x_min", "y_min", "x_max", "y_max"))
                if min(x1 - x0, y1 - y0) < a.min_px:
                    continue
                c = COLOURS.get(b["class"], (255, 255, 255))
                cv2.rectangle(src, (x0, y0), (x1, y1), c, 2)
                fx, fy = ow / sw, oh / sh
                cv2.rectangle(out, (int(x0 * fx), int(y0 * fy)), (int(x1 * fx), int(y1 * fy)), c, 2)
                cv2.putText(
                    out,
                    b["class"],
                    (int(x0 * fx), max(14, int(y0 * fy) - 4)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.55,
                    c,
                    2,
                    cv2.LINE_AA,
                )
            src = cv2.resize(src, (half, int(half * sh / sw)))
            out = cv2.resize(out, (half, src.shape[0]))
            frame = np.hstack([src, out])
            ok = r["accepted"] == "1"
            head = (
                f"UNITY src {s}   |   X2 out {r['out_frame']}  scene sim {float(r['similarity']):.2f}  "
                f"{'ACCEPTED' if ok else 'rejected: ' + r['reason']}"
            )
            cv2.rectangle(frame, (0, 0), (frame.shape[1], 30), (0, 0, 0), -1)
            cv2.putText(
                frame,
                head,
                (10, 21),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                (120, 255, 120) if ok else (120, 160, 255),
                1,
                cv2.LINE_AA,
            )
            cv2.imwrite(str(tmp / f"{n:06d}.jpg"), frame, [cv2.IMWRITE_JPEG_QUALITY, 90])

        inp = [
            "ffmpeg",
            "-y",
            "-loglevel",
            "error",
            "-framerate",
            str(a.fps),
            "-i",
            str(tmp / "%06d.jpg"),
        ]
        # Baseline-profile H.264 plays in more players than High; WebM (VP8) plays in
        # Ubuntu's default player and browsers without extra codecs.
        mp4 = run / f"{name}.mp4"
        subprocess.run(
            [
                *inp,
                "-c:v",
                "libx264",
                "-profile:v",
                "baseline",
                "-level",
                "4.0",
                "-pix_fmt",
                "yuv420p",
                "-crf",
                "23",
                "-movflags",
                "+faststart",
                str(mp4),
            ],
            check=True,
        )
        webm = run / f"{name}.webm"
        subprocess.run(
            [*inp, "-c:v", "libvpx", "-b:v", "3M", "-crf", "10", "-pix_fmt", "yuv420p", str(webm)],
            check=True,
        )
        print(
            f"wrote {mp4}, {webm} and {tmp}/ ({len(rows)} frames at {a.fps} fps = {len(rows) / a.fps:.0f} s)"
        )


if __name__ == "__main__":
    main()
