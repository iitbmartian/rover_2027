"""What a message gives the filter."""

import pytest
from rover_histogram_filter.measurements import (
    body_values,
    gps_position,
    imu_attitude,
    imu_rate_values,
    quaternion_from_rpy,
    rpy_from_quaternion,
    wheel_values,
)

pytestmark = pytest.mark.unit
COV = [float(i) for i in range(36)]


def test_a_wheel_gives_vx_and_vy_with_their_variances():
    assert wheel_values((1.0, 2.0, 3.0), COV) == {"vx": (1.0, 0.0), "vy": (2.0, 7.0)}


def test_the_body_gives_the_yaw_rate_and_gps_the_position():
    assert body_values(0.4, COV) == {"vyaw": (0.4, 35.0)}
    assert gps_position((5.0, 6.0, 7.0), COV) == (5.0, 6.0, 0.0, 7.0)
    assert imu_rate_values(0.3, [0.0] * 8 + [0.5]) == {"vyaw": (0.3, 0.5)}


def test_the_imu_attitude_is_the_angles_of_its_quaternion_or_nothing():
    q = quaternion_from_rpy(0.1, -0.2, 0.7)
    assert rpy_from_quaternion(*q) == pytest.approx((0.1, -0.2, 0.7))
    roll, pitch, yaw, variance = imu_attitude(q, [0.0] * 8 + [0.3])
    assert (roll, pitch, yaw, variance) == pytest.approx((0.1, -0.2, 0.7, 0.3))
    assert imu_attitude(q, [-1.0] + [0.0] * 8) is None
