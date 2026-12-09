"""The health rows as a DiagnosticArray on mobility/health."""

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue

LEVELS = {"ok": DiagnosticStatus.OK, "warn": DiagnosticStatus.WARN, "error": DiagnosticStatus.ERROR}


class HealthDiagnostics:
    """Publishes the rows of HealthRows as one array: the drive first, then each wheel.

    Example:
        HealthDiagnostics(node).send(HealthRows.of(report), node.get_clock().now().to_msg())
    """

    def __init__(self, node):
        self.publisher = node.create_publisher(DiagnosticArray, "health_report", 10)

    def send(self, rows, stamp):
        """rows: the Row list of HealthRows.of. stamp: a builtin_interfaces Time."""
        array = DiagnosticArray()
        array.header.stamp = stamp
        array.status = [self._status(row) for row in rows]
        self.publisher.publish(array)

    @staticmethod
    def _status(row):
        status = DiagnosticStatus(name=row.name, hardware_id="mobility")
        status.level = LEVELS[row.level]
        status.message = row.message
        status.values = [KeyValue(key=key, value=value) for key, value in row.values.items()]
        return status
