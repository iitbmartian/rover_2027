"""Which wheels' data and commands may be used, from the boards' health reports."""


class BoardGate:
    """A wheel counts only while its board reported ready in a fresh hw/<w>/health.

    Args:
        required: False lets every wheel through (a bench without board nodes).
        timeout: s after which a report no longer counts.

    Example:
        gate = BoardGate(required=True, timeout=2.0)
        gate.take(msg, now)          # msg: a BoardHeartbeat
        gate.open("fl", now)
        gate.flags("fl")             # the status bits set in the newest report
    """

    def __init__(self, required, timeout):
        self.required, self.timeout = required, timeout
        self._reports = {}  # board -> (ready, flags, when)

    def take(self, msg, now):
        """A BoardHeartbeat received at `now` seconds."""
        self._reports[msg.board] = (bool(msg.ready), frozenset(msg.flags), now)

    def open(self, wheel, now):
        """True while this wheel's board is ready in a report that still counts."""
        if not self.required:
            return True
        ready, _, then = self._reports.get(wheel, (False, frozenset(), None))
        return ready and then is not None and 0.0 <= now - then <= self.timeout

    def flags(self, wheel):
        """The status bits of the newest report of this wheel, empty before any."""
        return self._reports.get(wheel, (False, frozenset(), None))[1]
