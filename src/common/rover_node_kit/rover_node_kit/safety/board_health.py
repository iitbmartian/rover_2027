"""What the CAN managers report about the boards, and for how long a report counts. No ROS."""

from rover_msgs.msg import BoardHealth


class BoardHealthReports:
    """The newest report of each bus: which boards are healthy while it is fresh.

    Args:
        required: False means no report is waited for (a bench without can_manager).
        timeout: s after which a report no longer counts.

    Example:
        reports = BoardHealthReports(required=True, timeout=2.0)
        reports.take(msg.boards, now, "can/can0/health")
        any("fl" in healthy for healthy in reports.fresh(now))
    """

    def __init__(self, required, timeout):
        self.required, self.timeout = required, timeout
        self._reports = {}  # topic -> (healthy boards, when), one report for each bus

    def take(self, boards, now, source=""):
        """The report on one health topic: its boards, received at `now` seconds."""
        self._reports[source] = ({b.name for b in boards if b.state == BoardHealth.HEALTHY}, now)

    def fresh(self, now):
        """The healthy boards of every report that still counts."""
        return [h for h, time in self._reports.values() if 0.0 <= now - time <= self.timeout]
