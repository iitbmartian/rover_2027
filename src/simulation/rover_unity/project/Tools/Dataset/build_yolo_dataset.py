#!/usr/bin/env python3
"""
Build an Ultralytics YOLO dataset from recorded trajectories and their aligned
X2 runs.

    python3 build_yolo_dataset.py <dataset_root> --out <dataset_root>/../yolo_x2

Sources, per trajectory under <dataset_root>:
    unity  every --unity-every-th Unity frame (default 3, about 8 fps) with its labels
    X2     every ACCEPTED frame of every aligned run (align.csv from align_x2.py),
           excluding held duplicates unless --include-held

The split is BY TRAJECTORY, never by frame: neighbouring frames are nearly
identical, so a frame-level split would leak the validation set into training.
By default trajectories are assigned in sorted order, the last one to val (and
with five or more, the second-last to test); --split overrides it, e.g.
    --split traj_s0001=train,traj_s0002=train,traj_s0003=val

Images are hard-linked when the output is on the same drive (no extra disk),
copied otherwise. A manifest.csv records where every image came from, so a
model can later be evaluated per scenario or per family.

Synthetic calibration trajectories are skipped. Nothing in the inputs is modified.
"""

import argparse
import csv
import json
import os
import shutil
import sys
from pathlib import Path


def read_csv(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(line for line in f if not line.startswith("#")))


def place(src: Path, dst: Path, mode: str) -> str:
    dst.parent.mkdir(parents=True, exist_ok=True)
    if dst.exists():
        dst.unlink()
    if mode == "link":
        try:
            os.link(src, dst)
            return "link"
        except OSError:
            pass
    shutil.copy2(src, dst)
    return "copy"


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("root", type=Path, help="dataset root holding one folder per trajectory")
    ap.add_argument("--out", type=Path, required=True, help="output dataset folder (created)")
    ap.add_argument(
        "--unity-every", type=int, default=3, help="keep every Nth Unity frame (default 3)"
    )
    ap.add_argument("--no-unity", action="store_true", help="X2 frames only")
    ap.add_argument("--no-x2", action="store_true", help="Unity frames only")
    ap.add_argument(
        "--prompts", default="", help="comma list of prompt ids to include (default: all aligned)"
    )
    ap.add_argument(
        "--include-held",
        action="store_true",
        help="keep X2 frames of the held first/last source frame",
    )
    ap.add_argument("--split", default="", help="explicit traj=split list (train/val/test)")
    ap.add_argument("--copy", action="store_true", help="copy images instead of hard-linking")
    a = ap.parse_args()

    trajs = []
    for d in sorted(p for p in a.root.iterdir() if p.is_dir()):
        mp = d / "meta.json"
        if not mp.exists():
            continue
        meta = json.loads(mp.read_text())
        if meta.get("synthetic") or not meta.get("frames"):
            continue
        if meta.get("subsequence_of"):
            # A clip cut from another trajectory (make_subsequence.py) for experiments:
            # it duplicates frames of its parent, which would leak across splits.
            print(f"skip {d.name}: a clip of {meta['subsequence_of'].get('traj')}")
            continue
        trajs.append((d, meta))
    if not trajs:
        sys.exit(f"no recorded trajectories under {a.root}")

    classes = trajs[0][1].get("classes", [])
    for d, m in trajs:
        if m.get("classes", []) != classes:
            sys.exit(
                f"class list of {d.name} {m.get('classes')} differs from {classes}; refusing to mix"
            )

    split = {}
    if a.split:
        for item in a.split.split(","):
            k, v = item.split("=")
            if v not in ("train", "val", "test"):
                sys.exit(f"bad split '{v}' for {k}")
            split[k.strip()] = v.strip()
    else:
        names = [d.name for d, _ in trajs]
        for n in names:
            split[n] = "train"
        if len(names) >= 2:
            split[names[-1]] = "val"
        if len(names) >= 5:
            split[names[-2]] = "test"
    prompts = set(p for p in a.prompts.split(",") if p)
    mode = "copy" if a.copy else "link"

    a.out.mkdir(parents=True, exist_ok=True)
    manifest = []
    counts = {}

    def add(
        img: Path,
        lab: Path | None,
        s: str,
        traj: str,
        source: str,
        family: str,
        frame: int,
        src_frame: int,
    ):
        stem = f"{traj}__{source}__{frame:06d}"
        how = place(img, a.out / "images" / s / (stem + img.suffix), mode)
        lines = lab.read_text() if lab and lab.exists() else ""
        (a.out / "labels" / s).mkdir(parents=True, exist_ok=True)
        (a.out / "labels" / s / (stem + ".txt")).write_text(lines)
        n_boxes = sum(1 for line in lines.splitlines() if line.strip())
        manifest.append(
            [s, stem + img.suffix, traj, source, family, frame, src_frame, n_boxes, how]
        )
        key = (s, source)
        counts[key] = counts.get(key, 0) + 1

    for d, meta in trajs:
        s = split.get(d.name)
        if s is None:
            print(f"skip {d.name}: not in --split")
            continue
        if not a.no_unity:
            for i in range(0, int(meta["frames"]), max(1, a.unity_every)):
                add(
                    d / "unity" / "rgb" / f"{i:06d}.jpg",
                    d / "unity" / "labels" / f"{i:06d}.txt",
                    s,
                    d.name,
                    "unity",
                    "unity",
                    i,
                    i,
                )
        if not a.no_x2 and (d / "x2").exists():
            for run in sorted(p for p in (d / "x2").iterdir() if p.is_dir()):
                if prompts and run.name not in prompts:
                    continue
                if not (run / "align.csv").exists():
                    print(f"skip {d.name}/{run.name}: not aligned (run align_x2.py)")
                    continue
                family = ""
                if (run / "session.json").exists():
                    family = json.loads((run / "session.json").read_text()).get("family", "")
                for r in read_csv(run / "align.csv"):
                    if r["accepted"] != "1" or (r.get("held") == "1" and not a.include_held):
                        continue
                    add(
                        run / "rgb" / r["image"],
                        run / "labels" / (Path(r["image"]).stem + ".txt"),
                        s,
                        d.name,
                        run.name,
                        family,
                        int(r["out_frame"]),
                        int(r["src_frame"]),
                    )

    yaml = [f"path: {a.out.resolve()}", "train: images/train", "val: images/val"]
    if any(k[0] == "test" for k in counts):
        yaml.append("test: images/test")
    yaml.append("names:")
    yaml += [f"  {i}: {c}" for i, c in enumerate(classes)]
    (a.out / "data.yaml").write_text("\n".join(yaml) + "\n")

    with open(a.out / "manifest.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(
            ["split", "image", "traj", "source", "family", "frame", "src_frame", "boxes", "placed"]
        )
        w.writerows(manifest)

    print(f"dataset written to {a.out}")
    for (s, src), n in sorted(counts.items()):
        print(f"  {s:5s} {src:8s} {n:6d}")
    print(f"  classes: {classes}; splits by trajectory: {split}")


if __name__ == "__main__":
    main()
