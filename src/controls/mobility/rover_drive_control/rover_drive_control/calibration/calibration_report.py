"""The calibration row of mobility/diagnostics."""

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus

PERIOD = 1.0  # s


class CalibrationReport:
    """Says every second which wheels are not calibrated and which sensors disagree.

    Example:
        CalibrationReport(node, tracks)  # tracks: {wheel: WheelTrack}
    """

    def __init__(self, node, tracks):
        self._node, self._tracks = node, tracks
        self._publisher = node.create_publisher(DiagnosticArray, "mobility/diagnostics", 10)
        node.create_timer(PERIOD, self.publish)

    @staticmethod
    def verdict(tracks):
        """(level, message): an error for wheels whose sensors disagree, a warning for unverified
        ones."""
        apart = [wheel for wheel, track in tracks.items() if track.disagrees]
        if apart:
            return DiagnosticStatus.ERROR, f"magnet and quadrature disagree: {', '.join(apart)}"
        unverified = [wheel for wheel, track in tracks.items() if not track.calibration.verified]
        if unverified:
            return DiagnosticStatus.WARN, f"unverified: {', '.join(unverified)}"
        return DiagnosticStatus.OK, "calibrated"

    def publish(self):
        level, message = self.verdict(self._tracks)
        row = DiagnosticStatus(
            name="wheel_boards: calibration",
            hardware_id="mobility",
            level=level,
            message=message,
        )
        array = DiagnosticArray(status=[row])
        array.header.stamp = self._node.get_clock().now().to_msg()
        self._publisher.publish(array)
