"""The OpenCV window, behind a small class so that tests can stand in for it."""

import cv2


class CvWindow:
    def __init__(self, title, on_click):
        """on_click(x_norm, y_norm) is called with fractions of the picture that was clicked."""
        self.title = title
        self._size = (0, 0)
        self._on_click = on_click
        cv2.namedWindow(title, cv2.WINDOW_NORMAL)
        cv2.setMouseCallback(title, self._mouse)

    def _mouse(self, event, x, y, flags, parameter):
        width, height = self._size
        if event == cv2.EVENT_LBUTTONDOWN and width and height:
            self._on_click(x / width, y / height)

    def show(self, picture):
        """Draw the picture and return the pressed key, -1 for none."""
        self._size = (picture.shape[1], picture.shape[0])
        cv2.imshow(self.title, picture)
        return cv2.waitKeyEx(1)

    def closed(self):
        """True once the person closed the window."""
        return cv2.getWindowProperty(self.title, cv2.WND_PROP_VISIBLE) < 1

    def close(self):
        cv2.destroyAllWindows()
