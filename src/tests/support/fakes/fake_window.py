"""A stand-in for OpenCvWindow: nothing is drawn, keys and clicks are put in by the test."""

import threading


class FakeWindow:
    """Keeps what was shown. Keys and clicks wait for poll_key, as in the real window, which
    gives clicks to its callback from inside poll_key."""

    def __init__(self, title="fake"):
        self.title = title
        self.shown = []  # (image, caption)
        self.open = True
        self.closed = False
        self._keys = []
        self._clicks = []
        self._callback = None
        self._lock = threading.Lock()

    def press(self, code):
        with self._lock:
            self._keys.append(code)

    def click(self, x_norm, y_norm):
        with self._lock:
            self._clicks.append((x_norm, y_norm))

    def on_click(self, callback):
        self._callback = callback

    def show(self, image, caption):
        self.shown.append((image.copy(), caption))

    def poll_key(self):
        with self._lock:
            clicks, self._clicks = self._clicks, []
            key = self._keys.pop(0) if self._keys else -1
        for x_norm, y_norm in clicks:
            self._callback(x_norm, y_norm)
        return key

    def is_open(self):
        return self.open

    def close(self):
        self.closed = True

    @property
    def caption(self):
        return self.shown[-1][1] if self.shown else None
