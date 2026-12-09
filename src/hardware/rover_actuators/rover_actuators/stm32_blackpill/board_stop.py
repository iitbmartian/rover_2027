"""Whether the wheel boards may be driven, from can_manager's report. No ROS."""

from rover_node_kit.safety.board_health import BoardHealthReports
from rover_node_kit.values.wheels import WHEELS


class BoardStop(BoardHealthReports):
    """Blocks the drive unless every wheel board is healthy in a fresh can/health.

    Args:
        required: False never blocks (a bench without can_manager).
        timeout: s after which a report no longer counts.

    Example:
        stop = BoardStop(required=True, timeout=2.0)
        stop.take(msg.boards, now)
        duty = 0.0 if stop.blocked(now) else duty
    """

    def blocked(self, now):
        """Why nothing but zero duty may be sent, empty when the drive may run."""
        if not self.required:
            return ""
        reports = self.fresh(now)
        if not reports:
            return "no fresh can/health"
        missing = [w for w in WHEELS if not any(w in healthy for healthy in reports)]
        return f"wheel board not healthy: {', '.join(missing)}" if missing else ""
