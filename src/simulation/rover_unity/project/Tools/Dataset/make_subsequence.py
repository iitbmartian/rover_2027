#!/usr/bin/env python3
"""
Cut a short window out of a recorded trajectory as a trajectory of its own, for
cheap X2 experiments (a 12 s clip instead of 60 s).

    python3 make_subsequence.py <root>/traj_s0001 --seconds 12 [--start FRAME] [--id NAME]

Without --start, the window with the most judgeable objects (boxes at least
--min-px on their short side) is chosen. Frames are renumbered from 0 and
copied with their labels, boxes.csv rows and poses; meta.json records where the
window came from. Nothing in the source trajectory is changed.
"""

import argparse
import csv
import json
import shutil
import sys
from collections import defaultdict
from pathlib import Path


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("traj", type=Path)
    ap.add_argument("--seconds", type=float, default=12)
    ap.add_argument("--start", type=int, help="first frame (default: the most object-rich window)")
    ap.add_argument("--min-px", type=int, default=12)
    ap.add_argument("--id", help="name of the new trajectory (default <traj>_f<start>_<n>s)")
    a = ap.parse_args()

    meta = json.loads((a.traj / "meta.json").read_text())
    fps, total = float(meta["fps"]), int(meta["frames"])
    n = min(total, int(round(a.seconds * fps)))

    boxes = defaultdict(list)
    with open(a.traj / "unity" / "boxes.csv", newline="") as f:
        for r in csv.DictReader(f):
            boxes[int(r["frame"])].append(r)
    score = [
        sum(
            1
            for b in boxes[i]
            if min(int(b["x_max"]) - int(b["x_min"]), int(b["y_max"]) - int(b["y_min"])) >= a.min_px
        )
        for i in range(total)
    ]

    if a.start is None:
        run = sum(score[:n])
        best, best_at = run, 0
        for s in range(1, total - n + 1):
            run += score[s + n - 1] - score[s - 1]
            if run > best:
                best, best_at = run, s
        start = best_at
    else:
        start = max(0, min(a.start, total - n))

    new_id = a.id or f"{a.traj.name}_f{start}_{int(round(n / fps))}s"
    out = a.traj.parent / new_id
    if out.exists():
        sys.exit(f"exists: {out}")
    (out / "unity" / "rgb").mkdir(parents=True)
    (out / "unity" / "labels").mkdir(parents=True)

    for k in range(n):
        i = start + k
        shutil.copy2(
            a.traj / "unity" / "rgb" / f"{i:06d}.jpg", out / "unity" / "rgb" / f"{k:06d}.jpg"
        )
        lab = a.traj / "unity" / "labels" / f"{i:06d}.txt"
        if lab.exists():
            shutil.copy2(lab, out / "unity" / "labels" / f"{k:06d}.txt")

    def renumber(name, frame_key="frame"):
        src = a.traj / "unity" / name
        if not src.exists():
            return
        with open(src, newline="") as f:
            rows = list(csv.DictReader(f))
            fields = rows[0].keys() if rows else []
        with open(out / "unity" / name, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(fields))
            w.writeheader()
            for r in rows:
                i = int(r[frame_key])
                if start <= i < start + n:
                    r = dict(r)
                    r[frame_key] = str(i - start)
                    if "image" in r:
                        r["image"] = f"{i - start:06d}.jpg"
                    if "t" in r:
                        r["t"] = f"{(i - start) / fps:.4f}"
                    w.writerow(r)

    renumber("boxes.csv")
    renumber("frames.csv")

    sub_boxes = sum(len(boxes[start + k]) for k in range(n))
    new_meta = dict(
        meta,
        traj_id=new_id,
        frames=n,
        boxes=sub_boxes,
        subsequence_of={"traj": a.traj.name, "start": start, "frames": n},
    )
    (out / "meta.json").write_text(json.dumps(new_meta, indent=2) + "\n")
    print(
        f"wrote {out}: frames {start}-{start + n - 1} of {a.traj.name}, {sub_boxes} boxes, "
        f"{sum(score[start:start + n])} of them >= {a.min_px} px"
    )


if __name__ == "__main__":
    main()
