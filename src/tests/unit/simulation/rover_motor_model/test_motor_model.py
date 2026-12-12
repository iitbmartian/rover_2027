"""Motor model and joint plant."""

import pytest
from rover_motor_model.joint_plant import JointPlant
from rover_motor_model.motor_model import MotorModel
from rover_motor_model.motor_settings import MotorParams, PlantParams

pytestmark = pytest.mark.unit


def test_motor_stall_torque_and_no_load_speed():
    # 377.2 * 0.0119 * 0.46 * 24 / 0.4 = 123.89 N m, 24 / (0.0119 * 377.2) = 5.347 rad/s
    m = MotorParams()
    assert MotorModel.torque(m, 1.0, 0.0) == pytest.approx(123.887568)
    assert m.no_load_speed == pytest.approx(5.346783, rel=1e-6)
    assert MotorModel.torque(m, 1.0, m.no_load_speed) == pytest.approx(0.0, abs=1e-9)
    assert MotorModel.torque(m, 5.0, 0.0) == pytest.approx(123.887568)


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
