"""What a message gives a source."""

import numpy as np
import pytest
from rover_aekf_paper.ekf_core import Source
from rover_aekf_paper.measurements import (
    body_values,
    gps_values,
    imu_values,
    pick,
    wheel_values,
)
from rover_aekf_paper.model import quaternion_from_rpy

pytestmark = pytest.mark.unit

COV = [float(i) for i in range(36)]


def test_a_wheel_gives_its_three_velocities_with_their_variances():
    values = wheel_values((1.0, 2.0, 3.0), COV)
    assert values == {"vx": (1.0, 0.0), "vy": (2.0, 7.0), "vz": (3.0, 14.0)}


def test_the_body_velocity_gives_the_yaw_rate_and_gps_gives_x_and_y():
    assert body_values(0.4, COV) == {"vyaw": (0.4, 35.0)}
    assert gps_values((5.0, 6.0, 7.0), COV) == {"x": (5.0, 0.0), "y": (6.0, 7.0)}


def test_the_imu_gives_roll_pitch_and_the_rates():
    q = quaternion_from_rpy(0.1, -0.2, 0.7)
    values = imu_values(
        q, [0.1, 0, 0, 0, 0.2, 0, 0, 0, 0.3], (1.0, 2.0, 3.0), [0.5, 0, 0, 0, 0.6, 0, 0, 0, 0.7]
    )
    assert values["roll"] == pytest.approx((0.1, 0.1))
    assert values["pitch"] == pytest.approx((-0.2, 0.2))
    assert values["vroll"] == (1.0, 0.5) and values["vyaw"] == (3.0, 0.7)
    assert "yaw" not in values


def test_an_imu_without_orientation_gives_only_the_rates():
    values = imu_values((0, 0, 0, 1), [-1.0] + [0.0] * 8, (1.0, 2.0, 3.0), [0.1] * 9)
    assert sorted(values) == ["vpitch", "vroll", "vyaw"]


def test_pick_gives_the_states_of_the_source_in_its_order_or_nothing():
    source = Source("imu", (4, 3))  # pitch, roll
    z, variance = pick(source, {"roll": (1.0, 0.1), "pitch": (2.0, 0.2), "yaw": (9.0, 9.0)})
    assert list(z) == [2.0, 1.0] and list(variance) == [0.2, 0.1]
    assert pick(source, {"roll": (1.0, 0.1)}) is None
    assert isinstance(z, np.ndarray)
