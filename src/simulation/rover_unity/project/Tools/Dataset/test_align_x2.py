#!/usr/bin/env python3
"""
Self-test for align_x2.py against a fake X2 run with a known answer.

    python3 test_align_x2.py <a trajectory folder with unity/rgb, e.g. calib_counter>

The fake run is built from the trajectory's own frames, made hard on purpose:
  - restyled: channels swapped, gamma 0.6, Gaussian noise, slight blur
  - a different size and aspect (832x512 from 1280x720, so a centre crop)
  - latency that grows by 3 ms per output frame (a growing backlog)
  - every output kept (keep_every 1), plus a held last frame
  - five corrupted outputs (three shifted 12 %, two rotated 10 degrees, so the
    geometry no longer matches the labels) that must be rejected
and a synthetic box around the frame centre so box transfer through the crop
can be checked to the pixel. Everything is written to a temporary copy; the
trajectory itself is not touched.

Pass criteria: every corrupted frame rejected; at least 98 % of the rest
accepted, each matched to exactly its true source frame; geometry "crop";
transferred boxes within 1.5 px of the expected position.
"""

import csv
import json
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent


def main():
    src_traj = Path(sys.argv[1])
    meta = json.loads((src_traj / "meta.json").read_text())
    n, fps, W, H = meta["frames"], meta["fps"], meta["width"], meta["height"]
    OW, OH = 832, 512

    tmp = Path(tempfile.mkdtemp(prefix="align_test_"))
    traj = tmp / src_traj.name
    shutil.copytree(src_traj / "unity" / "rgb", traj / "unity" / "rgb")
    meta = dict(meta, synthetic=False, classes=["thing"])
    (traj / "meta.json").write_text(json.dumps(meta))

    # One box per source frame around the centre: (440,250)-(840,470) in 1280x720.
    bx0, by0, bx1, by1 = 440, 250, 840, 470
    with open(traj / "unity" / "boxes.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(
            [
                "frame",
                "image",
                "class_id",
                "class",
                "instance",
                "x_min",
                "y_min",
                "x_max",
                "y_max",
                "cx",
                "cy",
                "w",
                "h",
                "visible_px",
            ]
        )
        for i in range(n):
            w.writerow(
                [
                    i,
                    f"{i:06d}.jpg",
                    0,
                    "thing",
                    "box",
                    bx0,
                    by0,
                    bx1,
                    by1,
                    (bx0 + bx1) / 2 / W,
                    (by0 + by1) / 2 / H,
                    (bx1 - bx0) / W,
                    (by1 - by0) / H,
                    9999,
                ]
            )

    run = traj / "x2" / "FAKE"
    (run / "rgb").mkdir(parents=True)
    period = 1000.0 / fps
    shown = [1000.0 + i * period for i in range(n)]
    with open(run / "src_frames.csv", "w") as f:
        f.write("wall_ms,src_frame\n" + "".join(f"{t:.3f},{i}\n" for i, t in enumerate(shown)))

    # Centre crop to the output aspect, as X2 might.
    f = (OW / OH) / (W / H)
    cw = W * f
    cx0 = (W - cw) / 2
    rng = np.random.default_rng(0)
    corrupt = {20, 33, 47, 58, 71}
    truth = {}
    rows = []
    n_out = n + 12  # 12 extra outputs while the last frame is held
    for k in range(n_out):
        s = min(k, n - 1)
        t = shown[s] + 600 + 3 * k + (k - s) * period
        img = cv2.imread(str(traj / "unity" / "rgb" / f"{s:06d}.jpg"))
        img = img[:, int(round(cx0)) : int(round(cx0 + cw))]
        img = cv2.resize(img, (OW, OH), interpolation=cv2.INTER_AREA)
        img = img[:, :, [1, 2, 0]]  # restyle
        img = np.clip(255 * (img / 255.0) ** 0.6 + rng.normal(0, 8, img.shape), 0, 255).astype(
            np.uint8
        )
        img = cv2.GaussianBlur(img, (3, 3), 0.8)
        if k in corrupt:  # geometry broken
            if k % 2:
                img = np.roll(img, int(0.12 * OW), axis=1)
            else:
                M = cv2.getRotationMatrix2D((OW / 2, OH / 2), 10, 1.0)
                img = cv2.warpAffine(img, M, (OW, OH), borderMode=cv2.BORDER_REFLECT)
        name = f"{k:06d}.jpg"
        cv2.imwrite(str(run / "rgb" / name), img, [cv2.IMWRITE_JPEG_QUALITY, 90])
        rows.append(f"{k},{t:.3f},{k / fps:.4f},{k + 1},{name}\n")
        truth[name] = s
    with open(run / "out_frames.csv", "w") as f:
        f.write(
            "# capture mode: synthetic\nout_frame,wall_ms,media_time,presented_frames,saved\n"
            + "".join(rows)
        )

    r = subprocess.run(
        [sys.executable, "-I", str(HERE / "align_x2.py"), str(traj), "--qa", "4"],
        capture_output=True,
        text=True,
    )
    print(r.stdout.strip() or r.stderr.strip())
    if r.returncode:
        sys.exit("FAIL: aligner exited with an error")

    al = list(csv.DictReader(open(run / "align.csv")))
    corrupt_names = {f"{k:06d}.jpg" for k in corrupt}
    rejected_corrupt = sum(1 for a in al if a["image"] in corrupt_names and a["accepted"] == "0")
    clean = [a for a in al if a["image"] not in corrupt_names]
    acc = [a for a in clean if a["accepted"] == "1"]
    exact = sum(1 for a in acc if int(a["src_frame"]) == truth[a["image"]])
    summ = json.loads((run / "align_summary.json").read_text())

    # Expected box in the output after the centre crop.
    sx, sy = OW / cw, OH / H
    ex = ((bx0 - cx0) * sx, by0 * sy, (bx1 - cx0) * sx, by1 * sy)
    worst = 0.0
    for a in acc:
        line = (run / "labels" / (Path(a["image"]).stem + ".txt")).read_text().split()
        c, cxn, cyn, wn, hn = int(line[0]), *map(float, line[1:5])
        got = ((cxn - wn / 2) * OW, (cyn - hn / 2) * OH, (cxn + wn / 2) * OW, (cyn + hn / 2) * OH)
        worst = max(worst, max(abs(g - e) for g, e in zip(got, ex, strict=False)))

    checks = {
        "all corrupted frames rejected": rejected_corrupt == len(corrupt),
        "clean frames accepted >= 98%": len(acc) >= 0.98 * len(clean),
        "accepted frames matched exactly": exact == len(acc),
        "geometry detected as crop": summ["geometry"] == "crop",
        "boxes within 1.5 px": worst <= 1.5,
    }
    print(
        f"corrupt rejected {rejected_corrupt}/{len(corrupt)}, clean accepted {len(acc)}/{len(clean)}, "
        f"exact {exact}/{len(acc)}, geometry {summ['geometry']}, worst box error {worst:.2f} px, "
        f"latency median {summ['latency_ms']['median']} ms, drift {summ['latency_ms']['drift_ms_per_s']} ms/s"
    )
    for name, ok in checks.items():
        print(("PASS " if ok else "FAIL ") + name)
    shutil.rmtree(tmp)
    sys.exit(0 if all(checks.values()) else 1)


if __name__ == "__main__":
    main()
