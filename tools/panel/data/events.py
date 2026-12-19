"""The events log: what happened, newest last."""

import threading
import time
from collections import deque

from .snapshot import INFO, EventView


class EventLog:
    """A short list of EventView, safe to add to from any thread.

    Example:
        >>> log = EventLog()
        >>> log.add("brake engaged", "warn")
        >>> log.view()[-1].text
        'brake engaged'
    """

    def __init__(self, kept=200, now=time.time):
        self._events = deque(maxlen=kept)
        self._lock = threading.Lock()
        self._now = now
        self._last = ""

    def add(self, text, kind=INFO):
        """Add one event. The same words twice in a row count once (a held key repeats)."""
        text = " ".join(str(text).split())
        if not text:
            return
        with self._lock:
            if text == self._last:
                return
            self._last = text
            stamp = time.strftime("%H:%M:%S", time.localtime(self._now()))
            self._events.append(EventView(stamp, text, kind))

    def view(self) -> tuple:
        with self._lock:
            return tuple(self._events)
