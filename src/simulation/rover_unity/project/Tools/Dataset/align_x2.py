#!/usr/bin/env python3
"""
Pair every saved X2 output frame with the Unity frame it was made from, and
carry Unity's boxes over to it.

    python3 align_x2.py <dataset_root>/<traj>            # every finished X2 run
    python3 align_x2.py <dataset_root>/<traj> --prompt B00

Input (written by the web app's batch runner and by Unity):
    <traj>/meta.json, unity/rgb/*.jpg, unity/boxes.csv
    <traj>/x2/<prompt>/rgb/*.jpg, out_frames.csv, src_frames.csv, session.json

Output, per run, in <traj>/x2/<prompt>/:
    align.csv           out_frame,image,src_frame,similarity,latency_ms,accepted,reason
    labels/<image>.txt  YOLO labels for every ACCEPTED frame
    boxes.csv           same columns as unity/boxes.csv, plus src_frame
    align_summary.json  acceptance, similarity and latency statistics, geometry used
    qa_contact.jpg      a sample of accepted frames with their boxes drawn

How the pairing works
---------------------
X2 restyles appearance but keeps geometry, so edges survive the repaint even
when every colour changes. Each frame is reduced to a small, blurred
gradient-magnitude image, normalised, and compared by correlation. All output
frames are compared with all source frames in one matrix product, then a
monotonic alignment (outputs never go back in source time) picks the best
source for each output. A pairing is accepted only if it is similar enough AND
its latency (output time minus the time that source frame was on screen,
both on the browser's performance.now() clock) agrees with its neighbours.
Frames where X2 moved or invented geometry fail one test or the other, and
their boxes are not trusted.

If X2's output aspect differs from the source, the geometry that fits best
(stretch, or centre-crop to the output aspect) is chosen from the data and
recorded, and boxes are mapped through it; a box cut by the crop keeps only
if at least half of it is still in frame.

A synthetic trajectory (meta "synthetic": true, from
make_calibration_sequence.sh) has no boxes; its summary is also written to
<dataset_root>/calibration.json as the measured behaviour of the X2 path.
"""

import argparse
import csv
import json
import math
import random
import sys
from collections import defaultdict
from pathlib import Path

import cv2
import numpy as np

FEAT_H = 72  # feature height in pixels; width follows the aspect
CLASS_COLOURS = [
    (255, 89, 94),
    (138, 201, 38),
    (25, 130, 196),
    (255, 202, 58),
    (106, 76, 147),
    (255, 146, 43),
]


# ---------------------------------------------------------------------- io


def read_csv(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(line for line in f if not line.startswith("#")))


def load_gray(path, reduce=True):
    flag = cv2.IMREAD_REDUCED_GRAYSCALE_4 if reduce else cv2.IMREAD_GRAYSCALE
    img = cv2.imread(str(path), flag)
    if img is None:
        raise RuntimeError(f"cannot read {path}")
    return img


# ---------------------------------------------------------------- features


def feature(gray, crop, out_w, out_h):
    """Blurred gradient magnitude of the crop (fractions x0,y0,x1,y1), as a unit vector."""
    h, w = gray.shape
    x0, y0, x1, y1 = crop
    g = gray[int(round(y0 * h)) : int(round(y1 * h)), int(round(x0 * w)) : int(round(x1 * w))]
    g = cv2.resize(g, (out_w, out_h), interpolation=cv2.INTER_AREA).astype(np.float32)
    gx = cv2.Sobel(g, cv2.CV_32F, 1, 0, ksize=3)
    gy = cv2.Sobel(g, cv2.CV_32F, 0, 1, ksize=3)
    m = cv2.GaussianBlur(cv2.magnitude(gx, gy), (5, 5), 1.2).ravel()
    m -= m.mean()
    n = np.linalg.norm(m)
    return m / n if n > 1e-6 else m


def candidate_crops(src_aspect, out_aspect):
    """Geometries mapping a source frame onto the output frame, as source crops."""
    crops = {"stretch": (0.0, 0.0, 1.0, 1.0)}
    if abs(out_aspect / src_aspect - 1) > 0.01:
        if out_aspect < src_aspect:  # output narrower: crop the sides
            f = out_aspect / src_aspect
            crops["crop"] = ((1 - f) / 2, 0.0, (1 + f) / 2, 1.0)
        else:  # output wider: crop top and bottom
            f = src_aspect / out_aspect
            crops["crop"] = (0.0, (1 - f) / 2, 1.0, (1 + f) / 2)
    return crops


# --------------------------------------------------------------- alignment


def monotonic_best(sim):
    """For each row pick a column, non-decreasing down the rows, maximising the sum."""
    n, m = sim.shape
    back = np.zeros((n, m), dtype=np.int32)
    prev = np.zeros(m, dtype=np.float64)
    for k in range(n):
        # best previous total over columns <= j, and where it was
        idx = np.zeros(m, dtype=np.int32)
        run = prev.copy()
        for j in range(1, m):
            if run[j - 1] > run[j]:
                run[j] = run[j - 1]
                idx[j] = idx[j - 1]
            else:
                idx[j] = j
        back[k] = idx
        prev = run + sim[k]
    cols = np.zeros(n, dtype=np.int32)
    j = int(np.argmax(prev))
    for k in range(n - 1, -1, -1):
        cols[k] = j
        j = back[k, j]
    return cols


def running_median(values, half):
    out = np.empty(len(values))
    for i in range(len(values)):
        lo, hi = max(0, i - half), min(len(values), i + half + 1)
        out[i] = np.median(values[lo:hi])
    return out


# --------------------------------------------------------------- one run


def crop_edges(gray, x0, y0, x1, y1):
    """Zero-mean, unit-norm Sobel magnitude of a crop (inclusive-exclusive pixel box)."""
    g = gray[y0:y1, x0:x1].astype(np.float32)
    m = cv2.magnitude(
        cv2.Sobel(g, cv2.CV_32F, 1, 0, ksize=3), cv2.Sobel(g, cv2.CV_32F, 0, 1, ksize=3)
    ).ravel()
    m -= m.mean()
    n = np.linalg.norm(m)
    return m / n if n > 1e-6 else m


def box_survival(src_gray, out_gray, sb, ob, pad=4):
    """
    Edge correlation between an object's region in the Unity frame (source box
    sb) and the same region in the X2 frame (output box ob). Measured on the
    first real 60 s B00 run: objects present but restyled scored ~0.14-0.66,
    objects X2 had erased ~0.0-0.1.
    """
    sh, sw = src_gray.shape
    x0, y0, x1, y1 = (
        max(0, sb[0] - pad),
        max(0, sb[1] - pad),
        min(sw, sb[2] + pad),
        min(sh, sb[3] + pad),
    )
    a = crop_edges(src_gray, x0, y0, x1, y1)
    oh, ow = out_gray.shape
    fx, fy = (ob[2] - ob[0]) / max(1e-6, sb[2] - sb[0]), (ob[3] - ob[1]) / max(1e-6, sb[3] - sb[1])
    X0, Y0 = int(round(ob[0] - pad * fx)), int(round(ob[1] - pad * fy))
    X1, Y1 = int(round(ob[2] + pad * fx)), int(round(ob[3] + pad * fy))
    X0, Y0, X1, Y1 = max(0, X0), max(0, Y0), min(ow, X1), min(oh, Y1)
    if X1 - X0 < 3 or Y1 - Y0 < 3:
        return 0.0
    o = cv2.resize(out_gray[Y0:Y1, X0:X1], (x1 - x0, y1 - y0), interpolation=cv2.INTER_AREA)
    return float(a @ crop_edges(o, 0, 0, o.shape[1], o.shape[0]))


def align_run(
    traj,
    prompt_dir,
    meta,
    threshold,
    qa_n,
    box_keep=0.25,
    box_gone=0.10,
    box_min=12,
    objects="check",
):
    src_dir = traj / "unity" / "rgb"
    out_rows = [r for r in read_csv(prompt_dir / "out_frames.csv") if r["saved"]]
    src_log = [
        (float(r["wall_ms"]), int(r["src_frame"])) for r in read_csv(prompt_dir / "src_frames.csv")
    ]
    if not out_rows or not src_log:
        raise RuntimeError("no saved output frames or no source log")

    n_src = int(meta["frames"])
    src_w, src_h = int(meta["width"]), int(meta["height"])
    first_shown = {}
    for t, i in src_log:
        first_shown.setdefault(i, t)

    first_out = cv2.imread(str(prompt_dir / "rgb" / out_rows[0]["saved"]))
    out_h, out_w = first_out.shape[:2]
    feat_w = max(8, int(round(FEAT_H * out_w / out_h)))

    # Output features (the same for every geometry).
    O = np.stack(
        [
            feature(load_gray(prompt_dir / "rgb" / r["saved"]), (0, 0, 1, 1), feat_w, FEAT_H)
            for r in out_rows
        ]
    )

    # Candidates are only the source frames that were SHOWN: a paced run (stride
    # > 1) skips frames X2 never saw, and an in-between frame would otherwise win.
    shown = np.array(sorted(first_shown))
    # One frame period, measured from the log (a paced run is not meta fps).
    durs = defaultdict(float)
    for (t, i), nxt in zip(src_log, src_log[1:] + [(float("inf"), -1)], strict=False):
        durs[i] += nxt[0] - t
    finite = [d for d in durs.values() if math.isfinite(d)]
    period_ms = float(np.median(finite)) if finite else 1000.0 / float(meta["fps"])

    # Source features per candidate geometry; keep the one that fits best.
    src_gray = [load_gray(src_dir / f"{i:06d}.jpg") for i in shown]
    best = None
    for name, crop in candidate_crops(src_w / src_h, out_w / out_h).items():
        S = np.stack([feature(g, crop, feat_w, FEAT_H) for g in src_gray])
        sim = O @ S.T
        score = float(np.mean(sim.max(axis=1)))
        if best is None or score > best[1]:
            best = (name, score, crop, sim)
    geometry, _, crop, sim = best

    ci = monotonic_best(sim)
    chosen = sim[np.arange(len(ci)), ci]
    cols = shown[ci]
    out_t = np.array([float(r["wall_ms"]) for r in out_rows])
    src_t = np.array([first_shown.get(int(c), math.nan) for c in cols])
    latency = out_t - src_t

    good = chosen >= threshold
    lat_ok = np.ones(len(cols), dtype=bool)
    if good.sum() >= 5:
        med = np.full(len(cols), np.nan)
        med[good] = running_median(latency[good], 7)
        # fill gaps from the nearest good neighbour so rejected frames are judged too
        idx = np.where(good)[0]
        med = np.interp(np.arange(len(cols)), idx, med[good])
        frame_ms = period_ms
        lat_ok = np.abs(latency - med) <= max(150.0, 3 * frame_ms)
    # Some source frames stay on screen for a long time: the first while
    # generation warms up, the last while X2 drains its backlog, and in a
    # segmented run the first frame of every segment. Their "latency since first
    # shown" legitimately grows, so they are judged on similarity alone and
    # flagged as held (the dataset builder drops the duplicates). Held = on
    # screen for more than 3 frame periods in total, from the source log.
    on_screen = durs
    long_ms = 3 * period_ms
    held_src = {i for i, d in on_screen.items() if d > long_ms}
    held = np.array([int(c) in held_src for c in cols]) | (cols == 0) | (cols == n_src - 1)
    lat_ok |= held
    accepted = good & lat_ok & np.isfinite(latency)
    if objects == "trust":
        # Coherent frames only: X2 is tracking the moving source (latency on the
        # running median), never a held/stuck frame (the stuck start repaints the
        # first frame and invents things: a planet, a mallet rising from the ground).
        accepted &= ~held
        # Stuck: X2 kept repainting one source frame while the source moved on.
        # Paced at ~1 output per shown frame, more than 3 outputs on the same
        # source frame means X2 was not following its input.
        stuck = np.zeros(len(cols), dtype=bool)
        j = 0
        while j < len(cols):
            e = j
            while e + 1 < len(cols) and cols[e + 1] == cols[j]:
                e += 1
            if e - j + 1 > 3:
                stuck[j : e + 1] = True
            j = e + 1
        accepted &= ~stuck

    # ------------------------------------------------------------ write
    boxes_by_frame = defaultdict(list)
    boxes_csv = traj / "unity" / "boxes.csv"
    if boxes_csv.exists():
        for r in read_csv(boxes_csv):
            boxes_by_frame[int(r["frame"])].append(r)

    labels_dir = prompt_dir / "labels"
    labels_dir.mkdir(exist_ok=True)
    for old in labels_dir.glob("*.txt"):
        old.unlink()

    cx0, cy0, cx1, cy1 = crop[0] * src_w, crop[1] * src_h, crop[2] * src_w, crop[3] * src_h
    sx, sy = out_w / (cx1 - cx0), out_h / (cy1 - cy0)
    n_boxes = 0
    n_gone = n_tiny = n_ambiguous_frames = 0
    survival = []

    with (
        open(prompt_dir / "align.csv", "w", newline="") as fa,
        open(prompt_dir / "boxes.csv", "w", newline="") as fb,
    ):
        wa, wb = csv.writer(fa), csv.writer(fb)
        wa.writerow(
            [
                "out_frame",
                "image",
                "src_frame",
                "similarity",
                "latency_ms",
                "accepted",
                "held",
                "reason",
            ]
        )
        wb.writerow(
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
                "src_frame",
                "box_sim",
            ]
        )
        for k, r in enumerate(out_rows):
            reason = "" if accepted[k] else ("low similarity" if not good[k] else "latency outlier")
            wa.writerow(
                [
                    r["out_frame"],
                    r["saved"],
                    int(cols[k]),
                    f"{chosen[k]:.4f}",
                    f"{latency[k]:.1f}",
                    int(accepted[k]),
                    int(held[k]),
                    reason,
                ]
            )
            if not accepted[k]:
                continue
            frame_boxes = boxes_by_frame.get(int(cols[k]), [])
            src_gray = out_gray = None
            if frame_boxes:
                src_gray = cv2.imread(
                    str(src_dir / f"{int(cols[k]):06d}.jpg"), cv2.IMREAD_GRAYSCALE
                )
                out_gray = cv2.imread(str(prompt_dir / "rgb" / r["saved"]), cv2.IMREAD_GRAYSCALE)
            lines, rows_out, ambiguous = [], [], False
            for b in frame_boxes:
                x0, y0, x1, y1 = (
                    float(b["x_min"]),
                    float(b["y_min"]),
                    float(b["x_max"]),
                    float(b["y_max"]),
                )
                area = (x1 - x0) * (y1 - y0)
                X0, Y0 = (max(x0, cx0) - cx0) * sx, (max(y0, cy0) - cy0) * sy
                X1, Y1 = (min(x1, cx1) - cx0) * sx, (min(y1, cy1) - cy0) * sy
                if X1 - X0 < 4 or Y1 - Y0 < 4:
                    continue
                kept = (X1 - X0) / sx * (Y1 - Y0) / sy
                if area <= 0 or kept / area < 0.5:
                    continue
                # Per-object check: X2 can erase or replace an object while the scene
                # as a whole still matches. Too small to judge -> not labelled.
                if min(x1 - x0, y1 - y0) < box_min:
                    n_tiny += 1
                    continue
                bs = box_survival(
                    src_gray, out_gray, (int(x0), int(y0), int(x1), int(y1)), (X0, Y0, X1, Y1)
                )
                survival.append(bs)
                if objects == "trust":
                    pass  # keep every box; a detector verifies later
                elif bs <= box_gone:  # object gone: no box is the correct label
                    n_gone += 1
                    continue
                if objects != "trust" and bs < box_keep:  # half-erased: neither label is safe
                    ambiguous = True
                    break
                cx, cy, w, h = (
                    (X0 + X1) / 2 / out_w,
                    (Y0 + Y1) / 2 / out_h,
                    (X1 - X0) / out_w,
                    (Y1 - Y0) / out_h,
                )
                lines.append(f"{b['class_id']} {cx:.6f} {cy:.6f} {w:.6f} {h:.6f}")
                rows_out.append(
                    [
                        r["out_frame"],
                        r["saved"],
                        b["class_id"],
                        b["class"],
                        b["instance"],
                        round(X0),
                        round(Y0),
                        round(X1),
                        round(Y1),
                        f"{cx:.6f}",
                        f"{cy:.6f}",
                        f"{w:.6f}",
                        f"{h:.6f}",
                        b["visible_px"],
                        int(cols[k]),
                        f"{bs:.3f}",
                    ]
                )
            if ambiguous:
                accepted[k] = False
                n_ambiguous_frames += 1
                continue
            for row in rows_out:
                wb.writerow(row)
            (labels_dir / (Path(r["saved"]).stem + ".txt")).write_text(
                "\n".join(lines) + ("\n" if lines else "")
            )
            n_boxes += len(lines)

    # Rewrite align.csv now that frames with half-erased objects are known.
    with open(prompt_dir / "align.csv", "w", newline="") as fa:
        wa = csv.writer(fa)
        wa.writerow(
            [
                "out_frame",
                "image",
                "src_frame",
                "similarity",
                "latency_ms",
                "accepted",
                "held",
                "reason",
            ]
        )
        for k, r in enumerate(out_rows):
            if accepted[k]:
                reason = ""
            elif not good[k]:
                reason = "low similarity"
            elif not lat_ok[k]:
                reason = "latency outlier"
            else:
                reason = "object half-erased"
            wa.writerow(
                [
                    r["out_frame"],
                    r["saved"],
                    int(cols[k]),
                    f"{chosen[k]:.4f}",
                    f"{latency[k]:.1f}",
                    int(accepted[k]),
                    int(held[k]),
                    reason,
                ]
            )

    # ------------------------------------------------------------ summary
    acc_lat = latency[accepted & ~held]
    all_out = read_csv(prompt_dir / "out_frames.csv")
    wall = np.array([float(r["wall_ms"]) for r in all_out])
    out_fps = (
        (len(wall) - 1) / ((wall[-1] - wall[0]) / 1000)
        if len(wall) > 1 and wall[-1] > wall[0]
        else None
    )
    slope = None
    if (accepted & ~held).sum() >= 10:
        slope = float(
            np.polyfit(out_t[accepted & ~held] / 1000, acc_lat, 1)[0]
        )  # ms of latency per second
    summary = {
        "traj": traj.name,
        "prompt": prompt_dir.name,
        "saved_frames": len(out_rows),
        "accepted": int(accepted.sum()),
        "held": int((accepted & held).sum()),
        "accepted_fraction": round(float(accepted.mean()), 4),
        "rejected_low_similarity": int((~good).sum()),
        "rejected_latency": int((good & ~lat_ok).sum()),
        "boxes_written": n_boxes,
        "threshold": threshold,
        "objects": {
            "kept": n_boxes,
            "gone_dropped": n_gone,
            "tiny_dropped": n_tiny,
            "frames_rejected_half_erased": n_ambiguous_frames,
            "survival_median": round(float(np.median(survival)), 3) if survival else None,
            "survival_share_kept": round(float(np.mean(np.array(survival) >= box_keep)), 3)
            if survival
            else None,
            "box_keep": box_keep,
            "box_gone": box_gone,
            "box_min_px": box_min,
            "mode": objects,
        },
        "similarity": {
            "median": round(float(np.median(chosen)), 4),
            "p10": round(float(np.percentile(chosen, 10)), 4),
        },
        "latency_ms": {
            "median": round(float(np.median(acc_lat)), 1) if len(acc_lat) else None,
            "p95": round(float(np.percentile(acc_lat, 95)), 1) if len(acc_lat) else None,
            "drift_ms_per_s": round(slope, 2) if slope is not None else None,
        },
        "source_frames_covered": int(len(set(cols[accepted].tolist()))),
        "source_frames": n_src,
        "out_size": [out_w, out_h],
        "src_size": [src_w, src_h],
        "geometry": geometry,
        "src_crop": [round(c, 4) for c in crop],
        "out_fps_observed": round(out_fps, 2) if out_fps else None,
        "out_frames_total": len(all_out),
    }
    (prompt_dir / "align_summary.json").write_text(json.dumps(summary, indent=2) + "\n")

    if qa_n > 0 and accepted.any():
        contact_sheet(prompt_dir, [out_rows[k]["saved"] for k in np.where(accepted)[0]], qa_n, meta)
    return summary


def contact_sheet(prompt_dir, images, n, meta):
    """Draw labels on a sample of accepted frames and tile them, for a human to check."""
    rnd = random.Random(0)
    pick = sorted(rnd.sample(images, min(n, len(images))))
    names = meta.get("classes", [])
    tiles = []
    for name in pick:
        img = cv2.imread(str(prompt_dir / "rgb" / name))
        h, w = img.shape[:2]
        lab = prompt_dir / "labels" / (Path(name).stem + ".txt")
        for line in lab.read_text().split("\n") if lab.exists() else []:
            if not line.strip():
                continue
            c, cx, cy, bw, bh = line.split()
            c = int(c)
            x0, y0 = int((float(cx) - float(bw) / 2) * w), int((float(cy) - float(bh) / 2) * h)
            x1, y1 = int((float(cx) + float(bw) / 2) * w), int((float(cy) + float(bh) / 2) * h)
            col = CLASS_COLOURS[c % len(CLASS_COLOURS)][::-1]
            cv2.rectangle(img, (x0, y0), (x1, y1), col, 2)
            cv2.putText(
                img,
                names[c] if c < len(names) else str(c),
                (x0, max(12, y0 - 4)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                col,
                1,
                cv2.LINE_AA,
            )
        cv2.putText(
            img, name, (6, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2, cv2.LINE_AA
        )
        tiles.append(cv2.resize(img, (400, int(400 * h / w))))
    cols = 4
    th = max(t.shape[0] for t in tiles)
    while len(tiles) % cols:
        tiles.append(np.zeros_like(tiles[0]))
    rows = [
        np.hstack(
            [
                cv2.copyMakeBorder(t, 0, th - t.shape[0], 0, 0, cv2.BORDER_CONSTANT)
                for t in tiles[i : i + cols]
            ]
        )
        for i in range(0, len(tiles), cols)
    ]
    cv2.imwrite(str(prompt_dir / "qa_contact.jpg"), np.vstack(rows), [cv2.IMWRITE_JPEG_QUALITY, 88])


# --------------------------------------------------------------------- main


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("traj", type=Path, help="trajectory folder (contains meta.json)")
    ap.add_argument("--prompt", help="align one run only (default: every finished run)")
    ap.add_argument(
        "--threshold",
        type=float,
        default=0.55,
        help="minimum edge correlation to accept (default 0.55)",
    )
    ap.add_argument(
        "--box-keep",
        type=float,
        default=0.25,
        help="keep a box if its object correlates at least this much",
    )
    ap.add_argument(
        "--box-gone", type=float, default=0.10, help="object counts as erased at or below this"
    )
    ap.add_argument(
        "--box-min",
        type=int,
        default=12,
        help="boxes smaller than this (px) are not labelled on X2 frames",
    )
    ap.add_argument(
        "--objects",
        choices=["check", "trust"],
        default="check",
        help="check: per-object edge test (drops/rejects); trust: keep every box on coherent, non-held frames",
    )
    ap.add_argument("--qa", type=int, default=12, help="frames in the QA contact sheet (0 = none)")
    a = ap.parse_args()

    meta = json.loads((a.traj / "meta.json").read_text())
    runs = (
        sorted(p for p in (a.traj / "x2").iterdir() if p.is_dir())
        if (a.traj / "x2").exists()
        else []
    )
    if a.prompt:
        runs = [p for p in runs if p.name == a.prompt]
    runs = [p for p in runs if (p / "out_frames.csv").exists() and (p / "src_frames.csv").exists()]
    if not runs:
        sys.exit(f"no finished X2 runs under {a.traj / 'x2'}")

    summaries = []
    for run in runs:
        s = align_run(
            a.traj, run, meta, a.threshold, a.qa, a.box_keep, a.box_gone, a.box_min, a.objects
        )
        summaries.append(s)
        print(
            f"{run.name:10s} accepted {s['accepted']}/{s['saved_frames']} ({100 * s['accepted_fraction']:.0f}%)  "
            f"sim median {s['similarity']['median']:.2f}  latency {s['latency_ms']['median']} ms  "
            f"geometry {s['geometry']}  out {s['out_size'][0]}x{s['out_size'][1]}  boxes kept {s['boxes_written']}, "
            f"gone {s['objects']['gone_dropped']}, half-erased frames {s['objects']['frames_rejected_half_erased']}"
        )

    if meta.get("synthetic"):
        (a.traj.parent / "calibration.json").write_text(
            json.dumps({"from": a.traj.name, "runs": summaries}, indent=2) + "\n"
        )
        print(f"calibration written to {a.traj.parent / 'calibration.json'}")


if __name__ == "__main__":
    main()
