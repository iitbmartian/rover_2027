"""Contact sheet: Unity (top row) and each X2 run at fixed times into playback.

    python3 compare_sheet.py <root>/<traj> <out.jpg> RUN [RUN ...]
Needs align.csv in each run (run align_x2.py first)."""

import csv
import sys

import cv2
import numpy as np

T, out, runs = sys.argv[1], sys.argv[2], sys.argv[3:]
W, H = 320, 180
secs = [2.5, 5, 8, 11, 13.5]


def lab(im, t):
    cv2.rectangle(im, (0, 0), (W, 18), (0, 0, 0), -1)
    cv2.putText(im, t, (3, 13), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 255, 255), 1)
    return im


rows = []
for r in runs:
    d = f"{T}/x2/{r}"
    al = list(csv.DictReader(open(d + "/align.csv")))
    of = {
        l.split(",")[0]: float(l.split(",")[1])
        for l in open(d + "/out_frames.csv")
        if l[0].isdigit()
    }
    t0 = float(open(d + "/src_frames.csv").read().split("\n")[1].split(",")[0])
    cells, urow = [], []
    for s in secs:
        a = min(al, key=lambda a: abs((of[a["out_frame"]] - t0) / 1000 - s))
        im = cv2.resize(cv2.imread(d + "/rgb/" + a["image"]), (W, H))
        cells.append(
            lab(im, f"{r} t={s}s src {a['src_frame']}{'' if a['accepted']=='1' else ' REJ'}")
        )
        u = cv2.resize(cv2.imread(f"{T}/unity/rgb/%06d.jpg" % int(a["src_frame"])), (W, H))
        urow.append(lab(u, f"Unity src {a['src_frame']}"))
    if not rows:
        rows.append(np.hstack(urow))
    rows.append(np.hstack(cells))
cv2.imwrite(out, np.vstack(rows), [cv2.IMWRITE_JPEG_QUALITY, 85])
print("wrote", out)
