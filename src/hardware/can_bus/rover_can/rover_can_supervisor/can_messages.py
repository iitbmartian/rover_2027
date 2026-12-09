"""Conversions between ROS messages and the plain readings and rows of can_supervisor."""

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rover_msgs.msg import BoardHealth

from rover_can_supervisor.status.readings import BoardReading, HealthReading, Row

STATE_NAMES = {
    BoardHealth.UNKNOWN: "unknown",
    BoardHealth.HEALTHY: "healthy",
    BoardHealth.UNHEALTHY: "unhealthy",
    BoardHealth.LOST: "lost",
    BoardHealth.STOPPED: "stopped",
}
LEVELS = {"ok": DiagnosticStatus.OK, "warn": DiagnosticStatus.WARN, "error": DiagnosticStatus.ERROR}


class HealthMessage:
    """A CanHealth as a HealthReading. Holds no state.

    Example:
        reading = HealthMessage.reading(msg, now_seconds=node.get_clock().now().nanoseconds * 1e-9)
    """

    @staticmethod
    def reading(message, now_seconds):
        """The HealthReading of a CanHealth; now_seconds (node clock) gives the time in a state."""
        return HealthReading(
            connected=message.connected,
            bus_state=message.bus_state,
            bus_load=float(message.bus_load),
            driver_alive=message.driver_alive,
            driver_status=message.driver_status,
            unknown_ids=int(message.unknown_ids),
            error_frames=int(message.error_frames),
            boards=tuple(HealthMessage._board(b, now_seconds) for b in message.boards),
        )

    @staticmethod
    def _board(board, now_seconds):
        since = board.since.sec + board.since.nanosec * 1e-9
        return BoardReading(
            name=board.name,
            state=STATE_NAMES.get(board.state, "unknown"),
            node_id=int(board.node_id),
            reason=board.reason,
            in_state=now_seconds - since if since > 0.0 else -1.0,
            rx_rate=float(board.rx_rate),
            last_age=float(board.last_age),
            heartbeat_delay=float(board.heartbeat_delay),
        )


class StatusRows:
    """The rows of a DiagnosticArray published by StatusArray. Holds no state.

    Example:
        rows = StatusRows.of(message)   # one Row per status, values as text
    """

    @staticmethod
    def of(array):
        """The Row list of a DiagnosticArray."""
        levels = {value: name for name, value in LEVELS.items()}
        return [
            Row(
                status.name,
                levels.get(status.level, "error"),
                status.message,
                {item.key: item.value for item in status.values},
                status.hardware_id,
            )
            for status in array.status
        ]


class StatusArray:
    """The status rows as a DiagnosticArray. Holds no state.

    Example:
        publisher.publish(StatusArray.of(rows, node.get_clock().now().to_msg()))
    """

    @staticmethod
    def of(rows, stamp):
        """The DiagnosticArray of Rows; stamp is a builtin_interfaces Time."""
        array = DiagnosticArray()
        array.header.stamp = stamp
        array.status = [StatusArray._status(row) for row in rows]
        return array

    @staticmethod
    def _status(row):
        status = DiagnosticStatus(name=row.name, hardware_id=row.hardware_id)
        status.level = LEVELS[row.level]
        status.message = row.message
        status.values = [KeyValue(key=str(k), value=str(v)) for k, v in row.values.items()]
        return status
