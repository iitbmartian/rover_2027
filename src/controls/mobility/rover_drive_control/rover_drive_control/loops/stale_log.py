"""What the controller logs about wheels that lose their feedback, and how often. No ROS."""


class StaleLog:
    """Turns the changes of the stale wheels into log lines, a loss at most once per `period` s.

    A wheel that has never reported is not a loss and is never mentioned: the drive state and the
    health node already name it. A wheel is reported back, at once, only if its loss was reported.

    Example:
        log = StaleLog(period=5.0)
        for level, text in log.lines(stale, now_seconds):
            if level == "warn":
                logger.warn(text)
            else:
                logger.info(text)
    """

    LOST = "wheel {}: feedback lost, its loops give zero effort"
    BACK = "wheel {}: feedback is back, its loops run again"

    def __init__(self, period):
        self._period = period  # s between two lines about the same wheel
        self._stale = set()  # the wheels stale at the last call
        self._said = set()  # the wheels reported lost and not yet back
        self._last = {}  # wheel -> when a line about it was last logged

    def set_period(self, period):
        """The s between two lines about the same wheel, from now on."""
        self._period = period

    def lines(self, stale, now):
        """[(level, text)] for the changes since the last call; stale: a StaleFeedback."""
        wheels = stale.wheels()
        out = []
        for wheel in sorted(set(wheels) - self._stale):
            if wheels[wheel] != float("inf") and self._due(wheel, now):
                out.append(("warn", self.LOST.format(wheel)))
                self._said.add(wheel)
        for wheel in sorted(self._stale - set(wheels)):
            if wheel in self._said:
                self._said.discard(wheel)
                out.append(("info", self.BACK.format(wheel)))
        self._stale = set(wheels)
        return out

    def _due(self, wheel, now):
        last = self._last.get(wheel)
        if last is not None and now - last < self._period:
            return False
        self._last[wheel] = now
        return True
