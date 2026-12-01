#!/usr/bin/env python3
"""
Inspect a YOLO dataset: validate the label files, print statistics, and draw the
boxes back onto the images so you can eyeball them.

    pip install pillow
    python inspect_dataset.py Datasets/yolo --samples 16

Outputs annotated images to <root>/_review/<split>/ plus a contact sheet.
"""

import argparse
import random
import sys
from collections import Counter, defaultdict
from pathlib import Path

try:
    from PIL import Image, ImageDraw, ImageFont
except ImportError:
    sys.exit("Pillow is required:  pip install pillow")

IMAGE_EXTS = {".png", ".jpg", ".jpeg", ".bmp"}

PALETTE = [
    (255, 89, 94),
    (138, 201, 38),
    (25, 130, 196),
    (255, 202, 58),
    (106, 76, 147),
    (255, 146, 43),
    (0, 187, 249),
    (241, 91, 181),
]


def load_class_names(root: Path):
    yaml_path = root / "data.yaml"
    if yaml_path.exists():
        names, in_names = {}, False
        for line in yaml_path.read_text().splitlines():
            if line.strip().startswith("names:"):
                in_names = True
                continue
            if in_names:
                stripped = line.strip()
                if not stripped or not line.startswith(" "):
                    break
                if ":" in stripped:
                    idx, name = stripped.split(":", 1)
                    try:
                        names[int(idx.strip())] = name.strip()
                    except ValueError:
                        break
        if names:
            return [names[k] for k in sorted(names)]

    classes_path = root / "classes.txt"
    if classes_path.exists():
        return [l.strip() for l in classes_path.read_text().splitlines() if l.strip()]

    return []


def parse_label(path: Path, n_classes: int):
    """Returns (boxes, problems). Each box is (cls, cx, cy, w, h)."""
    boxes, problems = [], []
    if not path.exists():
        return boxes, ["missing label file"]

    for lineno, raw in enumerate(path.read_text().splitlines(), 1):
        line = raw.strip()
        if not line:
            continue
        parts = line.split()
        if len(parts) != 5:
            problems.append(f"line {lineno}: expected 5 fields, got {len(parts)}")
            continue
        try:
            cls = int(parts[0])
            cx, cy, w, h = (float(v) for v in parts[1:])
        except ValueError:
            problems.append(f"line {lineno}: unparseable numbers")
            continue

        if n_classes and not (0 <= cls < n_classes):
            problems.append(f"line {lineno}: class id {cls} outside 0..{n_classes - 1}")
        for name, v in (("cx", cx), ("cy", cy), ("w", w), ("h", h)):
            if not (0.0 <= v <= 1.0):
                problems.append(f"line {lineno}: {name}={v:.4f} outside 0..1")
        if w <= 0 or h <= 0:
            problems.append(f"line {lineno}: zero or negative size")
        if (
            cx - w / 2 < -1e-6
            or cx + w / 2 > 1 + 1e-6
            or cy - h / 2 < -1e-6
            or cy + h / 2 > 1 + 1e-6
        ):
            problems.append(f"line {lineno}: box extends past the image border")

        boxes.append((cls, cx, cy, w, h))

    return boxes, problems


def draw(image_path: Path, boxes, class_names, out_path: Path):
    img = Image.open(image_path).convert("RGB")
    W, H = img.size
    d = ImageDraw.Draw(img)
    try:
        font = ImageFont.truetype("DejaVuSans.ttf", max(12, W // 90))
    except OSError:
        font = ImageFont.load_default()

    for cls, cx, cy, w, h in boxes:
        x0 = (cx - w / 2) * W
        y0 = (cy - h / 2) * H
        x1 = (cx + w / 2) * W
        y1 = (cy + h / 2) * H
        color = PALETTE[cls % len(PALETTE)]
        d.rectangle([x0, y0, x1, y1], outline=color, width=max(2, W // 640))

        name = class_names[cls] if cls < len(class_names) else str(cls)
        text = f"{name}"
        tb = d.textbbox((0, 0), text, font=font)
        tw, th = tb[2] - tb[0], tb[3] - tb[1]
        ty = max(0, y0 - th - 4)
        d.rectangle([x0, ty, x0 + tw + 6, ty + th + 4], fill=color)
        d.text((x0 + 3, ty + 2), text, fill=(0, 0, 0), font=font)

    out_path.parent.mkdir(parents=True, exist_ok=True)
    img.save(out_path)
    return img


def contact_sheet(images, out_path: Path, cols=4, thumb_w=480):
    if not images:
        return
    rows = (len(images) + cols - 1) // cols
    ratio = images[0].size[1] / images[0].size[0]
    thumb_h = int(thumb_w * ratio)
    sheet = Image.new("RGB", (cols * thumb_w, rows * thumb_h), (20, 20, 20))
    for i, im in enumerate(images):
        sheet.paste(im.resize((thumb_w, thumb_h)), ((i % cols) * thumb_w, (i // cols) * thumb_h))
    sheet.save(out_path)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("root", nargs="?", default="Datasets/yolo", help="dataset root")
    ap.add_argument("--split", default="train")
    ap.add_argument("--samples", type=int, default=12, help="how many images to annotate (0 = all)")
    ap.add_argument("--seed", type=int, default=0)
    args = ap.parse_args()

    root = Path(args.root).expanduser().resolve()
    images_dir = root / "images" / args.split
    labels_dir = root / "labels" / args.split

    if not images_dir.is_dir():
        sys.exit(f"No images directory at {images_dir}")

    class_names = load_class_names(root)
    print(f"Dataset : {root}")
    print(f"Classes : {class_names if class_names else '(none found)'}")

    image_paths = sorted(
        p
        for p in images_dir.iterdir()
        if p.suffix.lower() in IMAGE_EXTS and not p.stem.endswith("_mask")
    )
    if not image_paths:
        sys.exit("No images found.")

    per_class = Counter()
    per_camera = Counter()
    boxes_per_image = []
    empty_images = []
    all_problems = defaultdict(list)
    areas, widths, heights = [], [], []
    edge_boxes = 0
    size = None

    annotated = {}

    for p in image_paths:
        boxes, problems = parse_label(labels_dir / f"{p.stem}.txt", len(class_names))
        if problems:
            all_problems[p.name] = problems

        camera = p.stem.rsplit("_", 1)[0]
        per_camera[camera] += 1
        boxes_per_image.append(len(boxes))
        if not boxes:
            empty_images.append(p.name)

        for cls, cx, cy, w, h in boxes:
            per_class[class_names[cls] if cls < len(class_names) else f"id {cls}"] += 1
            areas.append(w * h)
            widths.append(w)
            heights.append(h)
            if cx - w / 2 < 0.002 or cx + w / 2 > 0.998 or cy - h / 2 < 0.002 or cy + h / 2 > 0.998:
                edge_boxes += 1

        if size is None:
            size = Image.open(p).size

        annotated[p] = boxes

    total_boxes = sum(boxes_per_image)

    print("\n--- counts ---")
    print(f"images          : {len(image_paths)}  ({size[0]}x{size[1]})")
    for cam, n in sorted(per_camera.items()):
        print(f"  from {cam:<24} {n}")
    print(f"boxes           : {total_boxes}")
    print(
        f"boxes per image : min {min(boxes_per_image)}, "
        f"mean {total_boxes / len(image_paths):.2f}, max {max(boxes_per_image)}"
    )
    print(
        f"empty images    : {len(empty_images)} "
        f"({100 * len(empty_images) / len(image_paths):.1f}%)"
    )

    print("\n--- per class ---")
    for name, n in per_class.most_common():
        print(f"  {name:<24} {n:>6}  ({100 * n / max(1, total_boxes):.1f}%)")

    if areas:
        areas_sorted = sorted(areas)

        def pct(q):
            return areas_sorted[int(q * (len(areas_sorted) - 1))]

        print("\n--- box geometry (fraction of image) ---")
        print(f"  area   p05 {pct(0.05):.5f}   median {pct(0.5):.5f}   p95 {pct(0.95):.5f}")
        print(f"  width  median {sorted(widths)[len(widths)//2]:.4f}")
        print(f"  height median {sorted(heights)[len(heights)//2]:.4f}")
        tiny = sum(1 for a in areas if a * size[0] * size[1] < 100)
        print(f"  boxes under 100 px^2 : {tiny}")
        print(
            f"  boxes touching border: {edge_boxes} "
            f"({100 * edge_boxes / len(areas):.1f}%, these are truncated objects)"
        )

    if all_problems:
        print(f"\n--- problems in {len(all_problems)} file(s) ---")
        for fname, probs in list(all_problems.items())[:20]:
            print(f"  {fname}")
            for pr in probs[:5]:
                print(f"      {pr}")
        if len(all_problems) > 20:
            print(f"  ... and {len(all_problems) - 20} more")
    else:
        print("\nNo structural problems found in the label files.")

    # ---- visual review ----
    review_dir = root / "_review" / args.split
    chosen = list(annotated.items())
    if args.samples and args.samples < len(chosen):
        random.seed(args.seed)
        # bias towards images that actually contain objects
        with_boxes = [c for c in chosen if c[1]]
        without = [c for c in chosen if not c[1]]
        k = min(args.samples, len(with_boxes))
        chosen = random.sample(with_boxes, k)
        if without and len(chosen) < args.samples:
            chosen += random.sample(without, min(args.samples - len(chosen), len(without)))

    rendered = []
    for p, boxes in chosen:
        rendered.append(draw(p, boxes, class_names, review_dir / p.name))

    contact_sheet(rendered, review_dir / "_contact_sheet.jpg")
    print(f"\nAnnotated {len(rendered)} image(s) -> {review_dir}")
    print(f"Contact sheet            -> {review_dir / '_contact_sheet.jpg'}")


if __name__ == "__main__":
    main()
