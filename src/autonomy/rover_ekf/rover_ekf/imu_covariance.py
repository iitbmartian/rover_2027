"""The covariances the filter is given for the IMU, in place of the ones the source sends."""


def diagonal(x, y, z):
    return [x, 0.0, 0.0, 0.0, y, 0.0, 0.0, 0.0, z]


ORIENTATION = diagonal(0.1, 0.1, 0.05)  # yaw more confident
ANGULAR_VELOCITY = diagonal(0.01, 0.01, 0.01)
LINEAR_ACCELERATION = diagonal(0.01, 0.01, 0.01)
NO_ORIENTATION = -1.0  # sensor_msgs/Imu: first covariance element of an IMU without orientation


def orientation_covariance(received, replacement=ORIENTATION):
    """The replacement, unless the IMU says it has no orientation, which has to stay said."""
    return list(received) if received[0] == NO_ORIENTATION else list(replacement)
