"""Deflections become ramped axis values; the gripper servo integrates a rate and holds."""

import math

import pytest
from rover_arm_control.joint.joint_command import JointCommand

pytestmark = pytest.mark.unit

TOPS = {
    "base": 1.0,
    "shoulder": 0.5,
    "elbow": 0.5,
    "wrist_pitch": 1.0,
    "wrist_roll": 1.0,
    "gripper": 1.0,
    "gripper_servo": 0.5,
}


def steps(command, deflections, n, dt=0.1, braking=False):
    for _ in range(n):
        values = command.step(deflections, TOPS, dt, braking)
    return values


def test_a_full_deflection_ramps_up_to_its_top():
    command = JointCommand(ramp=2.0, stop_ramp=4.0)
    assert command.step({"shoulder": 1.0}, TOPS, 0.1)["shoulder"] == pytest.approx(0.1)
    assert steps(command, {"shoulder": 1.0}, 10)["shoulder"] == pytest.approx(0.5)


def test_every_axis_is_in_the_values_and_the_others_stay_at_zero():
    values = JointCommand(ramp=0.0, stop_ramp=0.0).step({"base": -1.0}, TOPS, 0.1)
    assert values == {
        "base": -1.0,
        "shoulder": 0.0,
        "elbow": 0.0,
        "wrist_pitch": 0.0,
        "wrist_roll": 0.0,
        "gripper": 0.0,
        "gripper_servo": 0.0,
    }


def test_letting_go_ramps_down_with_the_ramp_and_braking_with_the_stop_ramp():
    gentle = JointCommand(ramp=2.0, stop_ramp=4.0)
    hard = JointCommand(ramp=2.0, stop_ramp=4.0)
    steps(gentle, {"base": 1.0}, 5)
    steps(hard, {"base": 1.0}, 5)
    assert gentle.step({}, TOPS, 0.1)["base"] == pytest.approx(0.8)
    assert hard.step({}, TOPS, 0.1, braking=True)["base"] == pytest.approx(0.6)


def test_a_deflection_is_clamped_to_one_and_a_non_finite_one_counts_as_zero():
    command = JointCommand(ramp=0.0, stop_ramp=0.0)
    assert command.step({"elbow": 3.0, "base": math.nan}, TOPS, 0.1)["elbow"] == 0.5
    assert command.step({"elbow": 3.0, "base": math.nan}, TOPS, 0.1)["base"] == 0.0


def test_the_servo_deflection_is_a_rate_that_moves_and_holds_its_position():
    command = JointCommand(ramp=0.0, stop_ramp=0.0)
    assert command.step({"gripper_servo": 1.0}, TOPS, 0.1)["gripper_servo"] == pytest.approx(0.05)
    assert command.step({"gripper_servo": 1.0}, TOPS, 0.1)["gripper_servo"] == pytest.approx(0.1)
    assert command.step({}, TOPS, 0.1)["gripper_servo"] == pytest.approx(0.1)


def test_the_servo_position_stops_at_one_and_minus_one():
    command = JointCommand(ramp=0.0, stop_ramp=0.0)
    assert steps(command, {"gripper_servo": 1.0}, 30)["gripper_servo"] == 1.0
    assert steps(command, {"gripper_servo": -1.0}, 60)["gripper_servo"] == -1.0


def test_reset_stops_every_ramp_at_once_and_keeps_the_servo_position():
    command = JointCommand(ramp=2.0, stop_ramp=4.0)
    steps(command, {"base": 1.0, "gripper_servo": 1.0}, 5)
    held = command.step({}, TOPS, 0.0)["gripper_servo"]
    command.reset()
    values = command.step({}, TOPS, 0.1)
    assert values["base"] == 0.0
    assert values["gripper_servo"] == pytest.approx(held)


def test_moving_looks_at_the_velocity_axes_only():
    command = JointCommand(ramp=0.0, stop_ramp=0.0)
    assert not command.moving(command.step({"gripper_servo": 1.0}, TOPS, 0.1))
    assert command.moving(command.step({"gripper": 0.2}, TOPS, 0.1))
