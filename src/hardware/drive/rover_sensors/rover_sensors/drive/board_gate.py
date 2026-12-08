"""Which wheels' data may be used, from can_manager's report. No ROS."""

from rover_msgs.msg import BoardHealth


class BoardGate:
    """A wheel counts only while its board is healthy in a fresh can/health.

    Args:
        required: False lets every wheel through (a bench without can_manager).
        timeout: s after which a report no longer counts.

    Example:
        gate = BoardGate(required=True, timeout=2.0)
        gate.take(msg.boards, now)
        gate.open("fl", now)
    """

    def __init__(self, required, timeout):
        self.required, self.timeout = required, timeout
        self._healthy = set()
        self._time = None

    def take(self, boards, now):
        """A can/health report: its boards, received at `now` seconds."""
        self._healthy = {b.name for b in boards if b.state == BoardHealth.HEALTHY}
        self._time = now

    def open(self, wheel, now):
        """True while this wheel's data may be used."""
        if not self.required:
            return True
        fresh = self._time is not None and 0.0 <= now - self._time <= self.timeout
        return fresh and wheel in self._healthy
