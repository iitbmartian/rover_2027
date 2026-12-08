"""Whether the wheel boards may be driven, from can_manager's report. No ROS."""

from rover_msgs.msg import BoardHealth
from rover_node_kit.values.wheels import WHEELS


class BoardStop:
    """Blocks the drive unless every wheel board is healthy in a fresh can/health.

    Args:
        required: False never blocks (a bench without can_manager).
        timeout: s after which a report no longer counts.

    Example:
        stop = BoardStop(required=True, timeout=2.0)
        stop.take(msg.boards, now)
        duty = 0.0 if stop.blocked(now) else duty
    """

    def __init__(self, required, timeout):
        self.required, self.timeout = required, timeout
        self._healthy = set()
        self._time = None

    def take(self, boards, now):
        """A can/health report: its boards, received at `now` seconds."""
        self._healthy = {b.name for b in boards if b.state == BoardHealth.HEALTHY}
        self._time = now

    def blocked(self, now):
        """Why nothing but zero duty may be sent, empty when the drive may run."""
        if not self.required:
            return ""
        if self._time is None or not 0.0 <= now - self._time <= self.timeout:
            return "no fresh can/health"
        missing = [w for w in WHEELS if w not in self._healthy]
        return f"wheel board not healthy: {', '.join(missing)}" if missing else ""
