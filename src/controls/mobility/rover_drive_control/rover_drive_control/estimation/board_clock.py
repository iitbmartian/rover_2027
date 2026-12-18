"""The time of a sample on the node's clock, from the board's 6 bit clock."""

import math
from collections import deque
from dataclasses import dataclass


@dataclass(frozen=True)
class BoardClockSettings:
    """How long the smallest delay is looked for."""

    window: float = 1.0  # s of frames the smallest receive-minus-board offset is taken over


class BoardClock:
    """Gives each frame the time its board sampled it, on the node's clock.

    The board sends its millisecond clock modulo 64. The receive stamp resolves the wraps, and the
    smallest offset (receive stamp minus board time) over a window is the offset without bus or SPI
    delay, so the steps between samples are the board's own.

    Example:
        >>> clock = BoardClock(BoardClockSettings())
        >>> clock.sample_time(58, 64, 10.000), round(clock.sample_time(4, 64, 10.010), 3)
        (10.0, 10.01)
    """

    def __init__(self, settings):
        self._settings = settings
        self._offsets = deque()  # (receive stamp, offset of that frame)
        self._offset = None

    def configure(self, settings):
        """A new window while the clock runs; the offset stays."""
        self._settings = settings

    def clear(self):
        """Forget the offset; the next frame starts it again."""
        self._offsets.clear()
        self._offset = None

    def sample_time(self, board_time, board_time_range, stamp):
        """Time (s, node clock) of the sample. board_time and board_time_range in ms, stamp in s."""
        board = board_time / 1000.0
        wrap = board_time_range / 1000.0
        if self._offset is None:
            unwrapped = board
        else:  # the wrap that puts the board time nearest to where the offset says it should be
            unwrapped = board + wrap * round((stamp - self._offset - board) / wrap)
        self._take(stamp, stamp - unwrapped)
        return self._offset + unwrapped

    def _take(self, stamp, offset):
        self._offsets.append((stamp, offset))
        while self._offsets and stamp - self._offsets[0][0] > self._settings.window:
            self._offsets.popleft()
        self._offset = min(found for _, found in self._offsets)
        if not math.isfinite(self._offset):
            self.clear()
