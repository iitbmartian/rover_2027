"""Motor model and joint plant."""

import pytest
from rover_drive_adapter.motor.joint_plant import JointPlant
from rover_drive_adapter.motor.motor_model import MotorModel
from rover_drive_adapter.motor.motor_settings import MotorParams, PlantParams

pytestmark = pytest.mark.unit


def test_motor_stall_torque_and_no_load_speed():
    m = MotorParams()  # 50 * 0.03 * 24 / 0.5 = 72 N m, 24 / (0.03 * 50) = 16 rad/s
    assert MotorModel.torque(m, 1.0, 0.0) == pytest.approx(72.0)
    assert m.no_load_speed == pytest.approx(16.0)
    assert MotorModel.torque(m, 1.0, 16.0) == pytest.approx(0.0, abs=1e-9)
    assert MotorModel.torque(m, 5.0, 0.0) == pytest.approx(72.0)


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
