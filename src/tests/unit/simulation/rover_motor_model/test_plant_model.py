"""The DC motor model and the joint plant of the simulated drive."""

import pytest
from rover_motor_model.joint_plant import JointPlant
from rover_motor_model.motor_model import MotorModel
from rover_motor_model.motor_settings import DRIVE_MOTOR, MotorParams, PlantParams

pytestmark = pytest.mark.unit


def test_motor_torque_is_capped_and_drops_with_speed():
    stall = MotorModel.torque(DRIVE_MOTOR, 1.0, 0.0)
    assert abs(stall) <= DRIVE_MOTOR.max_torque
    assert MotorModel.torque(DRIVE_MOTOR, 1.0, DRIVE_MOTOR.no_load_speed) == pytest.approx(0.0)
    assert MotorModel.back_emf_damping(DRIVE_MOTOR) > 0.0


def test_settings_are_frozen():
    with pytest.raises(AttributeError):
        MotorParams().kt = 1.0


def test_a_joint_below_dry_friction_stays_still_and_end_stops_hold():
    plant = JointPlant(MotorParams(gear_ratio=100.0), PlantParams(0.05, 2.0, 1e9))
    plant.step(1.0, 0.01)
    assert plant.vel == 0.0
    plant = JointPlant(MotorParams(gear_ratio=100.0), PlantParams(0.05, 0.0, 0.0, -0.1, 0.1))
    for _ in range(200):
        plant.step(1.0, 0.01)
    assert plant.pos == pytest.approx(0.1)
