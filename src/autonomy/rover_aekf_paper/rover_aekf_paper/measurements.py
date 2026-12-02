"""The values of a message that a source measures, by state name, with their variances.

Plain numbers in, so that the node only reads the fields of its messages.
"""

import numpy as np

from rover_aekf_paper.model import STATE, rpy_from_quaternion

NO_ORIENTATION = -1.0  # sensor_msgs/Imu: first covariance element of an IMU without orientation


def pick(source, values):
    """(z, variance) of the states of `source`, from {state name: (value, variance)}, or None.

    None when the message does not carry one of them.
    """
    names = [STATE[i] for i in source.states]
    if any(n not in values for n in names):
        return None
    return (
        np.array([values[n][0] for n in names], dtype=float),
        np.array([values[n][1] for n in names], dtype=float),
    )


def wheel_values(linear, covariance):
    """From the twist of a wheel's Odometry: linear = (x, y, z), covariance the 36 values."""
    return {
        "vx": (linear[0], covariance[0]),
        "vy": (linear[1], covariance[7]),
        "vz": (linear[2], covariance[14]),
    }


def body_values(angular_z, covariance):
    """From the twist of wheel_odom/body: the yaw rate."""
    return {"vyaw": (angular_z, covariance[35])}


def imu_values(quaternion, orientation_covariance, rates, rate_covariance):
    """From an Imu: quaternion (x, y, z, w), its covariance (9), body rates, their covariance (9).

    An IMU without orientation (first covariance element -1) gives the rates only.
    """
    out = {
        "vroll": (rates[0], rate_covariance[0]),
        "vpitch": (rates[1], rate_covariance[4]),
        "vyaw": (rates[2], rate_covariance[8]),
    }
    if orientation_covariance[0] != NO_ORIENTATION:
        roll, pitch, _ = rpy_from_quaternion(*quaternion)
        out["roll"] = (roll, orientation_covariance[0])
        out["pitch"] = (pitch, orientation_covariance[4])
    return out


def gps_values(position, covariance):
    """From the pose of odometry/gps: position (x, y, z) and the 36 pose covariance values."""
    return {"x": (position[0], covariance[0]), "y": (position[1], covariance[7])}
