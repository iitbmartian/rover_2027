"""Duty shaping, joint mapping and the motor model of the shared adapter code."""

import math

import pytest
from rover_drive_adapter.command.duty_shaper import DutyShaper
from rover_drive_adapter.feedback.joint_map import JointMap
from rover_drive_adapter.joints.joint_names import DRIVE_JOINTS, JOINTS, STEER_JOINTS
from rover_drive_adapter.motor.joint_plant import JointPlant
from rover_drive_adapter.motor.motor_model import MotorModel
from rover_drive_adapter.motor.motor_settings import DRIVE_MOTOR, MotorParams, PlantParams

pytestmark = pytest.mark.unit


def test_the_joints_are_steering_then_drive_in_wheel_order():
    assert JOINTS == STEER_JOINTS + DRIVE_JOINTS
    assert STEER_JOINTS[0] == "fl_steer" and DRIVE_JOINTS[-1] == "br_drive"


def test_a_deadband_lifts_the_smallest_effort_and_keeps_full_range():
    assert DutyShaper.shape(0.5, deadband=0.2) == pytest.approx(0.6)
    assert DutyShaper.shape(1.0, deadband=0.2, max_duty=0.8) == pytest.approx(0.8)
    assert DutyShaper.shape(math.nan, deadband=0.2) == 0.0


def test_the_gate_holds_between_stop_and_start():
    assert DutyShaper.held(0.05, False, 0.1, 1.0, 0.1, 0.02) == (0.0, False)
    duty, on = DutyShaper.held(0.05, True, 0.1, 1.0, 0.1, 0.02)
    assert on and duty > 0.1


def test_a_steering_map_adds_its_offset_and_a_rate_does_not():
    joint = JointMap("fl_steer", "FLE", "joint_states", sign=-1.0, offset=0.5)
    assert joint.value(0.25) == pytest.approx(0.25)
    assert joint.rate(0.25) == pytest.approx(-0.25)
    assert JointMap("fl_drive", "FLW", "t").field == "velocity"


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
