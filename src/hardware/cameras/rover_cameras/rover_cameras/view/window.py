"""The OpenCV window of the viewer: shows a picture, reports clicks and keys. No rclpy.

Must be used from one thread, the one that created it: the Qt and GTK back ends of OpenCV draw and
call back only from inside poll_key.
"""

import os

import cv2

FONT = cv2.FONT_HERSHEY_SIMPLEX


class NoDisplayError(RuntimeError):
    """There is no screen to open a window on."""


class OpenCvWindow:
    """One window.

    Example:
        window = OpenCvWindow("Rover cameras")
        window.on_click(lambda x_norm, y_norm: print(x_norm, y_norm))
        window.show(picture, "grid")
        key = window.poll_key()  # -1 for none
    """

    def __init__(self, title):
        # Qt aborts the whole process when it finds no display, so look first
        if not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
            raise NoDisplayError(
                "the camera viewer needs a display: DISPLAY and WAYLAND_DISPLAY are not set. "
                "Run it on a screen, or leave gui:=false"
            )
        self.title = title
        self._shape = None  # of the picture last shown, which clicks are measured against
        self._on_click = None
        cv2.namedWindow(title, cv2.WINDOW_NORMAL)
        cv2.setMouseCallback(title, self._mouse)

    @staticmethod
    def fractions(x, y, shape):
        """(x_norm, y_norm) of pixel (x, y) in a picture of `shape`: fractions of its size, so
        they do not depend on the size of the window."""
        height, width = shape[:2]
        return x / width, y / height

    def on_click(self, callback):
        """Call callback(x_norm, y_norm) for a left click on the picture."""
        self._on_click = callback

    def _mouse(self, event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN and self._shape is not None and self._on_click:
            self._on_click(*self.fractions(x, y, self._shape))

    def show(self, image, caption):
        """Draw `caption` on a copy of `image` and show it."""
        shown = image.copy()
        cv2.putText(shown, caption, (8, 24), FONT, 0.6, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(shown, caption, (8, 24), FONT, 0.6, (255, 255, 255), 1, cv2.LINE_AA)
        self._shape = shown.shape
        cv2.imshow(self.title, shown)

    def poll_key(self):
        """The code of a key pressed since the last call, -1 for none. Draws and takes clicks."""
        return cv2.waitKeyEx(1)

    def is_open(self):
        """False once the operator closed the window."""
        return cv2.getWindowProperty(self.title, cv2.WND_PROP_VISIBLE) >= 1

    def close(self):
        try:
            cv2.destroyWindow(self.title)
        except cv2.error:
            pass  # the operator closed it already
