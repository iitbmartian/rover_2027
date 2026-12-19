"""Where each camera sits on the composited canvas, and which one a click hits. No rclpy, no cv2.

Mode 0 is a grid of all cameras. Mode N shows the Nth camera large on the left, the others as a
column of thumbnails on the right. The composer and the click handler both read this class, so what
is drawn and what a click selects cannot disagree.
"""

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class TileSizes:
    """Pixel sizes from configs/cameras/cameras.yaml."""

    tile_width: int  # grid mode
    tile_height: int
    main_width: int  # the large view
    main_height: int
    thumb_min_height: int


@dataclass(frozen=True)
class Box:
    """One camera's place: top left corner, size and its index."""

    index: int
    x: int
    y: int
    width: int
    height: int

    def holds(self, x, y):
        return self.x <= x < self.x + self.width and self.y <= y < self.y + self.height


class Layout:
    """The canvas of `count` cameras."""

    def __init__(self, count, sizes):
        if count < 1:
            raise ValueError("at least one camera is needed")
        self.count = count
        self.sizes = sizes

    def grid_shape(self):
        """(columns, rows) of a roughly square grid."""
        columns = math.ceil(math.sqrt(self.count))
        return columns, math.ceil(self.count / columns)

    def thumb_size(self):
        others = self.count - 1
        height = max(self.sizes.thumb_min_height, self.sizes.main_height // max(others, 1))
        return round(height * self.sizes.tile_width / self.sizes.tile_height), height

    def boxes(self, mode):
        """Where each camera is drawn in `mode`."""
        s = self.sizes
        if mode == 0:
            columns, _ = self.grid_shape()
            return [
                Box(i, (i % columns) * s.tile_width, (i // columns) * s.tile_height,
                    s.tile_width, s.tile_height)
                for i in range(self.count)
            ]  # fmt: skip
        main = mode - 1
        width, height = self.thumb_size()
        others = [i for i in range(self.count) if i != main]
        return [Box(main, 0, 0, s.main_width, s.main_height)] + [
            Box(index, s.main_width, row * height, width, height)
            for row, index in enumerate(others)
        ]

    def canvas_size(self, mode):
        """(width, height) of the picture in `mode`."""
        if mode == 0:
            columns, rows = self.grid_shape()
            return columns * self.sizes.tile_width, rows * self.sizes.tile_height
        boxes = self.boxes(mode)
        return max(b.x + b.width for b in boxes), max(b.y + b.height for b in boxes)

    def click(self, mode, x_norm, y_norm):
        """The mode a click at (x_norm, y_norm) of the canvas selects, or None for a miss.

        A camera in the grid or a thumbnail is shown large; the large view goes back to the grid.
        """
        if not (0.0 <= x_norm < 1.0 and 0.0 <= y_norm < 1.0):  # also refuses NaN
            return None
        width, height = self.canvas_size(mode)
        x, y = int(x_norm * width), int(y_norm * height)
        for box in self.boxes(mode):
            if box.holds(x, y):
                return 0 if box.index == mode - 1 else box.index + 1
        return None
