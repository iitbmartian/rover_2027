"""Stamps a frame of the biobox with this computer's time, from the board's uptime.

The board has no wall clock. INTERFACE.md's method: keep the offset between the board's uptime and
this clock, set at the first frame and lowered whenever a frame arrives sooner than predicted (the
least delayed frame is the best guess). A smaller sequence than before is a reboot.
"""


class BoardClock:
    """The offset of one board. Plain, no ROS: the time of arrival is an argument.

    Example:
        clock = BoardClock(layout.capture_wrap_ms)  # 2**32 for the board's uint32 uptime
        stamp = clock.stamp(header.capture_ms, header.sequence, time.time())  # s
    """

    def __init__(self, wrap_ms):
        self._wrap_ms = wrap_ms  # ms after which capture_ms starts again from 0
        self._offset = None  # s: this clock minus the board's uptime
        self._sequence = None
        self._capture_ms = None
        self._wraps = 0  # times capture_ms started again from 0 since the last reboot

    def stamp(self, capture_ms, sequence, arrival_s):
        """The time the frame was taken, in s of the clock that measured arrival_s."""
        if self._offset is not None and sequence < self._sequence:
            self._offset, self._wraps = None, 0  # a reboot: the uptime starts again
        elif self._offset is not None and capture_ms < self._capture_ms:
            self._wraps += 1  # the sequence went on, so the uptime wrapped
        self._sequence, self._capture_ms = sequence, capture_ms
        uptime_s = (capture_ms + self._wraps * self._wrap_ms) / 1000.0
        if self._offset is None or arrival_s - uptime_s < self._offset:
            self._offset = arrival_s - uptime_s
        return uptime_s + self._offset
