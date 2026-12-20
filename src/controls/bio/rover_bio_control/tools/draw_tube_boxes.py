"""Draw the tube boxes of one biobox on a camera frame and print them as YAML (needs a display).

    python3 tools/draw_tube_boxes.py frame.jpg --box 2

Ported from ABex calibrate_rois.py. Draw each box inside clear liquid: avoid sediment, the meniscus
and glare stripes. Paste the printed block below tube_boxes: in configs/bio/nodes/assay_model.yaml.
The frame must be a full size frame of that box's camera (image_width x image_height of that file).
"""

import argparse
import sys
from pathlib import Path

import cv2
import yaml
from rover_bio_control.assay.tube_boxes import TubeBox, TubeBoxError, TubeBoxes

CONFIG = Path(__file__).resolve().parents[5] / "configs" / "bio" / "nodes" / "assay_model.yaml"
WINDOW = "Draw tube boxes"
GREEN = (0, 255, 0)  # BGR
INDENT = " " * 6  # below assay_model, ros__parameters, tube_boxes


class TubeBoxDrawer:
    """Asks a person to drag one box per tube, then gives the boxes as YAML.

    Example:
        drawer = TubeBoxDrawer(TubeBoxDrawer.configured_tubes())
        print(drawer.yaml_block(2, drawer.select(frame).boxes))
    """

    def __init__(self, tubes):
        self._tubes = list(tubes)

    @staticmethod
    def configured_tubes(path=CONFIG):
        """The tubes of configs/bio/nodes/assay_model.yaml, in order."""
        with open(path, encoding="utf-8") as file:
            return list(yaml.safe_load(file)["assay_model"]["ros__parameters"]["tubes"])

    @staticmethod
    def yaml_block(box, boxes):
        """The box<N> block of tube_boxes, indented to paste into assay_model.yaml."""
        lines = [f"{INDENT}box{box}:"]
        for b in boxes:
            lines.append(f"{INDENT}  {b.name}: {{x: {b.x}, y: {b.y}, w: {b.w}, h: {b.h}}}  # px")
        return "\n".join(lines)

    def select(self, frame):
        """The boxes a person drags on frame. ESC on any tube stops without boxes."""
        preview = frame.copy()
        boxes = []
        try:
            for tube in self._tubes:
                boxes.append(self._select_one(preview, tube))
        finally:
            cv2.destroyAllWindows()
        height, width = frame.shape[:2]
        return TubeBoxes(width, height, tuple(boxes))

    @staticmethod
    def _select_one(preview, tube):
        print(
            f"Select [{tube}] inside clear liquid (avoid sediment, meniscus and glare), then ENTER."
        )
        x, y, w, h = (int(v) for v in cv2.selectROI(WINDOW, preview, False, True))
        if w == 0 or h == 0:
            raise TubeBoxError(f"selection for {tube} cancelled; nothing printed")
        cv2.rectangle(preview, (x, y), (x + w, y + h), GREEN, 2)
        cv2.putText(preview, tube, (x, max(15, y - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, GREEN, 2)
        return TubeBox(tube, x, y, w, h)

    def run(self, image, box):
        """Open image, let the person draw, print the YAML block of box."""
        frame = cv2.imread(str(image))
        if frame is None:
            sys.exit(f"Could not read {image}")
        drawn = self.select(frame)
        print(f"# frame {drawn.image_width}x{drawn.image_height}: image_width and image_height")
        print(self.yaml_block(box, drawn.boxes))


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawTextHelpFormatter
    )
    parser.add_argument("image", help="a full size frame of the box's camera")
    parser.add_argument("--box", type=int, required=True, choices=range(1, 5), help="box number")
    args = parser.parse_args()
    TubeBoxDrawer(TubeBoxDrawer.configured_tubes()).run(args.image, args.box)


if __name__ == "__main__":
    main()
