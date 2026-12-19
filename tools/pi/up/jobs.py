"""One action at a time, in a thread, with the lines it prints. No ROS."""

import threading
from collections import deque


class Busy(Exception):
    """Another action is still running."""


class JobRunner:
    """Runs a function that takes say(line); what it raises ends the job as failed.

    Example:
        jobs = JobRunner()
        jobs.start("stop", lambda say: say("stopped"))
        jobs.view()  # {"name": "stop", "running": False, "ok": True, "lines": ["stopped"]}
    """

    def __init__(self, kept_lines=400):
        self._lock = threading.Lock()
        self._lines = deque(maxlen=kept_lines)
        self._name, self._running, self._ok = "", False, None
        self._thread = None

    def start(self, name, work):
        with self._lock:
            if self._running:
                raise Busy(f"'{self._name}' is still running")
            self._name, self._running, self._ok = name, True, None
            self._lines.clear()
            self._thread = threading.Thread(target=self._work, args=(work,), daemon=True)
            self._thread.start()

    def _work(self, work):
        ok = False
        try:
            work(self._say)
            ok = True
        except Exception as error:  # shown to the operator, the server goes on
            self._say(f"FAILED: {error}")
        with self._lock:
            self._running, self._ok = False, ok

    def _say(self, line):
        with self._lock:
            self._lines.append(line)

    def view(self):
        with self._lock:
            return {
                "name": self._name,
                "running": self._running,
                "ok": self._ok,
                "lines": list(self._lines),
            }

    def wait(self, timeout=None):
        """Wait for the running job, if any."""
        if self._thread:
            self._thread.join(timeout)
