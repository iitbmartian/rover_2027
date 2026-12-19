"""A value over the last seconds, for a graph."""

from collections import deque


class Series:
    """The newest values of one reading, at most one per `gap` seconds, none older than `span`.

    Example:
        >>> series = Series(span=10.0, gap=0.1)
        >>> series.add(100.0, 1.5)
        >>> series.values()
        (1.5,)
    """

    def __init__(self, span, gap=0.0):
        self._span, self._gap = span, gap
        self._points = deque()  # (time, value)

    def add(self, now, value):
        """Keep value, unless the last one is younger than the gap."""
        if self._points and now - self._points[-1][0] < self._gap:
            return
        self._points.append((now, float(value)))
        while self._points and now - self._points[0][0] > self._span:
            self._points.popleft()

    def values(self) -> tuple:
        return tuple(value for _, value in self._points)

    def ages(self, now) -> tuple:
        """Seconds before now of each value, oldest first: the x axis of a graph."""
        return tuple(round(now - when, 3) for when, _ in self._points)

    def last(self):
        return self._points[-1][1] if self._points else None
