"""The row of each joint, and of the commands, as one DiagnosticArray on mobility/joint_health."""

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from rover_node_kit.node.topic_names import JOINT_HEALTH

PERIOD = 0.5  # s between two reports while nothing changes


class JointHealthReport:
    """Publishes the rows twice a second and at once when one changes.

    A row is (level, reason, board): the reason words are those of joint_reasons.py.

    Example:
        report = JointHealthReport(node)
        report.update({"fl_steer": (DiagnosticStatus.OK, "ok", "fl")}, now)  # now in seconds
    """

    def __init__(self, node, period=PERIOD):
        self._node = node
        self._period = period
        self._publisher = node.create_publisher(DiagnosticArray, JOINT_HEALTH, 10)
        self._rows = None
        self._sent = None

    def update(self, rows, now):
        """Take the rows {name: (level, reason, board)} at `now` seconds; publish if due."""
        due = self._sent is None or now - self._sent >= self._period
        if rows == self._rows and not due:
            return
        self._rows, self._sent = dict(rows), now
        array = DiagnosticArray()
        array.header.stamp = self._node.get_clock().now().to_msg()
        for name, (level, reason, board) in rows.items():
            array.status.append(
                DiagnosticStatus(name=name, hardware_id=board, level=level, message=reason)
            )
        self._publisher.publish(array)
