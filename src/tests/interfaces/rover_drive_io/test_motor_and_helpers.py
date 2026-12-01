"""Motor model, joint plant, input age and the JointState helpers."""

import math

import pytest
from rclpy.time import Time
from rover_drive_io.ages import age, fresh
from rover_drive_io.motor import JointPlant, MotorParams, PlantParams, motor_torque
from rover_drive_io.topics import JOINTS, joint_state_to_dicts, make_joint_state
from sensor_msgs.msg import JointState

pytestmark = pytest.mark.unit


def test_motor_stall_torque_and_no_load_speed():
    m = MotorParams()  # 50 * 0.03 * 24 / 0.5 = 72 N m, 24 / (0.03 * 50) = 16 rad/s
    assert motor_torque(m, 1.0, 0.0) == pytest.approx(72.0)
    assert m.no_load_speed == pytest.approx(16.0)
    assert motor_torque(m, 1.0, 16.0) == pytest.approx(0.0, abs=1e-9)
    assert motor_torque(m, 5.0, 0.0) == pytest.approx(72.0)


def test_dry_friction_stops_a_joint_without_chatter():
    plant = JointPlant(MotorParams(gear_ratio=100.0), PlantParams(0.05, 2.0, 3.0))
    plant.vel = 0.04
    for _ in range(50):
        plant.step(0.0, 0.001)
    assert plant.vel == 0.0
    where = plant.pos
    for _ in range(1000):
        plant.step(0.0, 0.001)
    assert plant.pos == where


def test_age_and_freshness():
    now, then = Time(seconds=10), Time(seconds=9.9)
    assert age(now, then) == pytest.approx(0.1)
    assert fresh(now, then, 0.2)
    assert not fresh(now, then, 0.05)
    assert not fresh(now, None, 1e9)


def test_a_time_in_the_future_is_not_fresh():
    # the clock jumped back
    assert not fresh(Time(seconds=1), Time(seconds=9), 100.0)


def test_joint_state_helpers_drop_values_that_are_not_finite():
    msg = JointState(name=["a", "b"], position=[1.0, math.nan], velocity=[math.inf, 2.0])
    assert joint_state_to_dicts(msg) == ({"a": 1.0}, {"b": 2.0}, {})


def test_make_joint_state_checks_the_lengths():
    assert list(make_joint_state(Time().to_msg(), JOINTS, effort=[0.5] * 8).effort) == [0.5] * 8
    with pytest.raises(ValueError):
        make_joint_state(Time().to_msg(), JOINTS, effort=[0.5])
