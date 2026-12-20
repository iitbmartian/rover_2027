"""Opens what takes long in a thread of its own, so that the screen never waits for it."""

import threading


class Opener:
    """One opening at a time. On a bad link to the rover a new ROS node takes seconds.

    Example:
        opener = Opener(lambda words: events.add(words, BAD))
        opener.start(lambda: bench.poll("duty"))
        opener.busy  # True until it is open
    """

    def __init__(self, failed):
        self._failed = failed
        self._lock, self._works = threading.Lock(), []

    @property
    def busy(self) -> bool:
        return bool(self._works)

    def start(self, work):
        """Run work() in the background; nothing when an opening still runs."""
        with self._lock:
            if self._works:
                return
            self._works.append(work)
        threading.Thread(target=self._run, daemon=True).start()

    def then(self, work):
        """Run work() now, or right after the opening that still runs."""
        with self._lock:
            if self._works:
                self._works.append(work)
                return
        work()

    def _run(self):
        while True:
            try:
                self._works[0]()
            except Exception as error:  # else the page would say "connecting" without a reason
                self._failed(str(error))
            with self._lock:
                self._works.pop(0)
                if not self._works:
                    return
