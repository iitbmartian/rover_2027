"""What a message gives the filter, as plain numbers. No ROS here."""

import math

NO_ORIENTATION = -1.0  # sensor_msgs/Imu: first covariance element of an IMU without orientation


def rpy_from_quaternion(x, y, z, w):
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return roll, pitch, yaw


def quaternion_from_rpy(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def wheel_values(linear, covariance):
    """From the twist of a wheel's Odometry: linear = (x, y, z), covariance the 36 values."""
    return {"vx": (linear[0], covariance[0]), "vy": (linear[1], covariance[7])}


def body_values(angular_z, covariance):
    """From the twist of wheel_odom/body: the yaw rate."""
    return {"vyaw": (angular_z, covariance[35])}


def imu_rate_values(rate_z, covariance):
    """From an Imu: the yaw rate and its variance."""
    return {"vyaw": (rate_z, covariance[8])}


def imu_attitude(quaternion, covariance):
    """(roll, pitch, yaw, yaw variance) of an Imu, None for one without orientation."""
    if covariance[0] == NO_ORIENTATION:
        return None
    roll, pitch, yaw = rpy_from_quaternion(*quaternion)
    return roll, pitch, yaw, covariance[8]


def gps_position(position, covariance):
    """(x, y, var x, var y) from the pose of odometry/gps."""
    return position[0], position[1], covariance[0], covariance[7]
