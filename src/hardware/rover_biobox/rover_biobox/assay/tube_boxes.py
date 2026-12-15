"""Where each tube sits in a frame of one biobox, and the crop of each tube.

Ported from ABex rois.py. The boxes are drawn with tools/draw_tube_boxes.py on a frame of the
camera and only fit frames of that size, so a frame of another size is refused instead of being cut
in the wrong place.
"""

from collections.abc import Mapping, Sequence
from dataclasses import dataclass

import numpy as np

FIX = "set them with tools/draw_tube_boxes.py"
SIDES = ("x", "y", "w", "h")


class TubeBoxError(ValueError):
    """The boxes do not fit the frame: another size, a box outside it, an empty or missing box."""


@dataclass(frozen=True)
class TubeBox:
    """One tube's box in pixels: top left corner (x, y), width w and height h."""

    name: str
    x: int
    y: int
    w: int
    h: int


@dataclass(frozen=True)
class TubeBoxes:
    """The boxes of every tube of one biobox, on the frame size they were drawn on.

    A box that is empty or reaches outside that frame is refused when the boxes are made.

    Example:
        boxes = TubeBoxes.from_parameters(["t1_bradford"], 800, 600,
                                          {"t1_bradford.x": 80, "t1_bradford.y": 200,
                                           "t1_bradford.w": 100, "t1_bradford.h": 200})
        crops = boxes.crop(frame)  # {"t1_bradford": 200x100 pixels}
    """

    image_width: int
    image_height: int
    boxes: tuple[TubeBox, ...]

    def __post_init__(self):
        for box in self.boxes:
            self._check(box)

    @classmethod
    def from_parameters(cls, tubes: Sequence[str], image_width, image_height, values: Mapping):
        """Boxes from values named "<tube>.x", ".y", ".w" and ".h", in tube order."""
        missing = [t for t in tubes if any(f"{t}.{side}" not in values for side in SIDES)]
        if missing:
            raise TubeBoxError(f"tube boxes missing for {missing}: {FIX}")
        boxes = tuple(TubeBox(t, *(int(values[f"{t}.{side}"]) for side in SIDES)) for t in tubes)
        return cls(int(image_width), int(image_height), boxes)

    def validate(self, frame: np.ndarray):
        """Raise TubeBoxError when frame is not of the size the boxes were drawn on."""
        height, width = frame.shape[:2]
        if (width, height) != (self.image_width, self.image_height):
            raise TubeBoxError(
                f"Frame is {width}x{height} but tube boxes were drawn on "
                f"{self.image_width}x{self.image_height}: camera resolution changed; fix the "
                f"camera setting or {FIX}"
            )

    def crop(self, frame: np.ndarray) -> dict[str, np.ndarray]:
        """{tube: its pixels} in tube order. Call validate first."""
        return {b.name: frame[b.y : b.y + b.h, b.x : b.x + b.w] for b in self.boxes}

    def _check(self, box):
        if box.w <= 0 or box.h <= 0:
            raise TubeBoxError(f"tube box {box.name} is empty: {FIX}")
        inside_x = box.x >= 0 and box.x + box.w <= self.image_width
        inside_y = box.y >= 0 and box.y + box.h <= self.image_height
        if not (inside_x and inside_y):
            raise TubeBoxError(
                f"tube box {box.name} {(box.x, box.y, box.w, box.h)} lies outside the "
                f"{self.image_width}x{self.image_height} frame"
            )
