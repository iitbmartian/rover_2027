"""The rows of a verdict as a DiagnosticArray on the health_report topic of a manager."""

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy

LEVELS = {
    "ok": DiagnosticStatus.OK,
    "warn": DiagnosticStatus.WARN,
    "error": DiagnosticStatus.ERROR,
    "stale": DiagnosticStatus.STALE,
}
# a verdict is state: the last one is what counts, and a late subscriber reads the next in a second
REPORT_QOS = QoSProfile(
    depth=1,
    reliability=QoSReliabilityPolicy.RELIABLE,
    durability=QoSDurabilityPolicy.VOLATILE,
)


class HealthDiagnostics:
    """Publishes Rows (see rules/verdict.py) as one DiagnosticArray, the domain first.

    Example:
        HealthDiagnostics(node).send(rules.judge(facts), node.get_clock().now().to_msg())
    """

    def __init__(self, node):
        self.publisher = node.create_publisher(DiagnosticArray, "health_report", REPORT_QOS)

    def send(self, rows, stamp):
        """rows: the Row list of a rules class. stamp: a builtin_interfaces Time."""
        array = DiagnosticArray()
        array.header.stamp = stamp
        array.status = [self._status(row) for row in rows]
        self.publisher.publish(array)

    @staticmethod
    def _status(row):
        status = DiagnosticStatus(name=row.name, hardware_id="health")
        status.level = LEVELS[row.level]
        status.message = row.message
        status.values = [KeyValue(key=key, value=value) for key, value in row.values.items()]
        return status
