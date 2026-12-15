"""Which wheels' data may be used, from can_manager's report. No ROS."""

from rover_node_kit.safety.board_health import BoardHealthReports


class BoardGate(BoardHealthReports):
    """A wheel counts only while its board is healthy in a fresh can/<bus>/health.

    Args:
        required: False lets every wheel through (a bench without can_manager).
        timeout: s after which a report no longer counts.

    Example:
        gate = BoardGate(required=True, timeout=2.0)
        gate.take(msg.boards, now)
        gate.open("fl", now)
    """

    def open(self, wheel, now):
        """True while this wheel's data may be used."""
        if not self.required:
            return True
        return any(wheel in healthy for healthy in self.fresh(now))
