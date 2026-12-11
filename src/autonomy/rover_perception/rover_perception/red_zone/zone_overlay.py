"""The operator's view of the detector: confirmed cells filled red, unconfirmed ones outlined
orange, the ROI line and the strip the soil model learns from. The red zone rule holds in every
mission, driven by hand or not, so the operator needs this as much as the planner needs the points.
"""

import cv2

# BGR colours of the drawing
RED = (0, 0, 255)
ORANGE = (0, 165, 255)
CYAN = (255, 255, 0)
GREEN = (0, 255, 0)
BLACK = (0, 0, 0)
WHITE = (255, 255, 255)


class ZoneOverlay:
    """Draws a Result on its frame.

    Example:
        image = ZoneOverlay(settings).draw(frame, result)  # at the work width
    """

    def __init__(self, settings, resize):
        self._settings = settings
        self._resize = resize  # the detector's resize, so cells land where they were found

    def draw(self, frame_bgr, result, label=""):
        s = self._settings
        image = self._resize(frame_bgr).copy()
        g, p = result.grid, result.grid.patch
        h, w = image.shape[:2]
        overlay = image.copy()
        for y, x in zip(*result.confirmed.nonzero(), strict=True):
            y1, x1 = g.y0 + y * p, x * p
            cv2.rectangle(overlay, (x1, y1), (x1 + p - 1, y1 + p - 1), RED, -1)
        image = cv2.addWeighted(overlay, s.overlay_alpha, image, 1 - s.overlay_alpha, 0)
        for y, x in zip(*(result.raw & ~result.confirmed).nonzero(), strict=True):
            y1, x1 = g.y0 + y * p, x * p
            cv2.rectangle(image, (x1, y1), (x1 + p - 1, y1 + p - 1), ORANGE, 1)
        cv2.line(image, (0, g.y0), (w, g.y0), CYAN, 1)
        sy = int(s.strip_top * h)
        cv2.rectangle(image, (int(s.strip_x0 * w), sy), (int(s.strip_x1 * w), h - 1), GREEN, 1)
        text = f"{result.ms['total']:.1f} ms  raw {int(result.raw.sum())}"
        text += f"  conf {int(result.confirmed.sum())}"
        if result.found:
            text = "RED ZONE  " + text
        if result.refit:
            text += "  REFIT"
        for i, line in enumerate([label, text]):
            if line:
                at = (8, 20 + 20 * i)
                cv2.putText(image, line, at, cv2.FONT_HERSHEY_SIMPLEX, 0.5, BLACK, 3)
                cv2.putText(image, line, at, cv2.FONT_HERSHEY_SIMPLEX, 0.5, WHITE, 1)
        return image
