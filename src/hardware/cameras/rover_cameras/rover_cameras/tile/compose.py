"""Draw the composited picture of a layout. A camera without a frame gets a NO SIGNAL tile."""

import cv2
import numpy as np

FONT = cv2.FONT_HERSHEY_SIMPLEX


def draw_label(image, text, x, y):
    """`text` on a dark patch with its lower left corner at (x, y)."""
    scale = max(0.35, min(1.0, image.shape[1] / 800.0))
    thickness = max(1, round(scale * 2))
    (width, height), base = cv2.getTextSize(text, FONT, scale, thickness)
    cv2.rectangle(image, (x, y - height - base - 4), (x + width + 8, y), (0, 0, 0), -1)
    cv2.putText(image, text, (x + 4, y - base - 2), FONT, scale, (255, 255, 255), thickness)


class Composer:
    """Turns one frame per camera into the picture that crosses the radio."""

    def __init__(self, layout, names):
        self.layout = layout
        self.names = names

    def draw(self, frames, mode):
        """frames: one BGR image or None per camera, in the order of names."""
        width, height = self.layout.canvas_size(mode)
        canvas = np.zeros((height, width, 3), dtype=np.uint8)
        for box in self.layout.boxes(mode):
            tile = canvas[box.y : box.y + box.height, box.x : box.x + box.width]
            frame = frames[box.index]
            if frame is None:
                draw_label(tile, "NO SIGNAL", box.width // 4, box.height // 2)
            else:
                tile[:] = cv2.resize(frame, (box.width, box.height))
            draw_label(tile, self.names[box.index], 4, box.height - 4)
        return canvas
