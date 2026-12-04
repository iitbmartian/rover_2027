"""The covariance the GPS conversion is given when the source sends none.

The simulator's GPS, like some receivers, leaves the covariance of its NavSatFix empty and says it
is unknown. A filter would read those zeros as an exact position. No ROS here.
"""

UNKNOWN = 0  # sensor_msgs/NavSatFix.COVARIANCE_TYPE_UNKNOWN
DIAGONAL_KNOWN = 2  # COVARIANCE_TYPE_DIAGONAL_KNOWN
HORIZONTAL_VARIANCE = 0.25  # m^2, of east and of north
VERTICAL_VARIANCE = 1.0  # m^2


def position_covariance(received, kind, horizontal=HORIZONTAL_VARIANCE, vertical=VERTICAL_VARIANCE):
    """(covariance, its type): the received ones, or the given variances when they are unknown."""
    if kind != UNKNOWN:
        return list(received), kind
    given = [horizontal, 0.0, 0.0, 0.0, horizontal, 0.0, 0.0, 0.0, vertical]
    return given, DIAGONAL_KNOWN
