"""Replace a capture worker whose open or read hangs. No rclpy."""


class StreamKeeper:
    """Holds the live worker of one camera and swaps it out when it is stuck.

    At most max_abandoned stuck threads are left behind: a camera that hangs every time must not
    pile them up. Beyond that the stuck worker stays until one of them returns.
    """

    def __init__(self, make_worker, open_timeout, read_timeout, max_abandoned):
        self._make_worker = make_worker
        self._timeouts = {"open": open_timeout, "read": read_timeout}
        self._max_abandoned = max_abandoned
        self._abandoned = []
        self.problem = ""  # why the camera is not delivering, empty when it is
        self.worker = make_worker()
        self.worker.start()

    def check(self):
        """Call regularly. True when a stuck worker was replaced."""
        what, seconds = self.worker.blocked_for()
        if what is None or seconds <= self._timeouts[what]:
            self.problem = self.worker.error
            return False
        self.problem = f"{what} hangs for {seconds:.0f} s"
        self._abandoned = [w for w in self._abandoned if w.thread.is_alive()]
        if len(self._abandoned) >= self._max_abandoned:
            return False
        self.worker.stop()
        self._abandoned.append(self.worker)
        self.worker = self._make_worker()
        self.worker.start()
        return True

    def latest(self):
        return self.worker.latest()

    def close(self):
        self.worker.stop()
        self.worker.thread.join(timeout=1.0)
