"""Keep reading one camera. One thread owns each capture from open to release. No rclpy.

A GStreamer read can block for ever on a wedged pipeline, and a thread cannot be killed. So the
thread is abandoned instead: it is told to stop, a new one is started, and the old one releases its
own capture if its call ever returns. Nothing else touches a capture.
"""

import threading
import time

# s between two failed reads, so a source that fails at once does not spin the CPU
FAILED_READ_PAUSE = 0.05


class CaptureWorker:
    """The thread of one capture: open, read, reopen after failures, release."""

    def __init__(self, open_capture, retry_period, max_failures, clock=time.monotonic):
        self._open = open_capture
        self._retry_period = retry_period
        self._max_failures = max_failures
        self._clock = clock
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._frame, self._count = None, 0
        self._blocked = None  # (what, since) while inside a call that may hang
        self.error = "connecting"  # empty while frames arrive
        self.thread = threading.Thread(target=self._run, daemon=True)

    def start(self):
        self.thread.start()

    def stop(self):
        self._stop.set()

    def latest(self):
        """(number of the newest frame, the frame), (0, None) before the first."""
        with self._lock:
            return self._count, self._frame

    def blocked_for(self):
        """(what, seconds) of the running open or read, (None, 0.0) between them."""
        blocked = self._blocked
        return (None, 0.0) if blocked is None else (blocked[0], self._clock() - blocked[1])

    def _call(self, what, function):
        self._blocked = (what, self._clock())
        try:
            return function()
        finally:
            self._blocked = None

    def _run(self):
        while not self._stop.is_set():
            try:
                capture = self._call("open", self._open)
            except RuntimeError as error:
                self.error = str(error)
            else:
                try:
                    self._read(capture)
                finally:
                    capture.release()
            self._stop.wait(self._retry_period)

    def _read(self, capture):
        failures = 0
        while not self._stop.is_set() and failures < self._max_failures:
            ok, frame = self._call("read", capture.read)
            if not ok:
                failures += 1
                self.error = "no frames"
                self._stop.wait(FAILED_READ_PAUSE)
                continue
            failures = 0
            self.error = ""
            with self._lock:
                self._frame, self._count = frame, self._count + 1
