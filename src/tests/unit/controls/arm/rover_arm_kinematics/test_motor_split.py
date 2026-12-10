"""The wrist mix and the split of the arm axes into the eight motor values."""

import math

import pytest
from rover_arm_kinematics.joints.arm_axes import AXES, ArmAxis
from rover_arm_kinematics.mixing.motor_split import MotorInverts, MotorSplit
from rover_arm_kinematics.mixing.wrist_mix import WristMix

pytestmark = pytest.mark.unit

STRAIGHT = MotorInverts(wrist_l=False, wrist_r=False, base_1=False, base_2=False)
MOTORS = ["wrist_l", "wrist_r", "base_1", "base_2", "shoulder", "elbow", "gripper", "gripper_servo"]


def test_the_axes_follow_the_field_order_of_arm_jog_and_only_the_servo_holds_a_position():
    assert [a.name for a in AXES] == [
        "base",
        "shoulder",
        "elbow",
        "wrist_pitch",
        "wrist_roll",
        "gripper",
        "gripper_servo",
    ]
    assert [a.name for a in AXES if a.position] == ["gripper_servo"]
    assert AXES[0] == ArmAxis("base", "top_base")


def test_roll_turns_both_wrist_motors_the_same_way_and_pitch_opposite_ways():
    assert WristMix().motors(roll=1.0, pitch=0.0) == (1.0, 1.0)
    assert WristMix().motors(roll=0.0, pitch=1.0) == (1.0, -1.0)
    assert WristMix().motors(roll=0.5, pitch=0.25) == (0.75, 0.25)


def test_pitch_same_way_swaps_the_roles_of_roll_and_pitch():
    mix = WristMix(pitch_same_way=True)
    assert mix.motors(roll=1.0, pitch=0.0) == (1.0, -1.0)
    assert mix.motors(roll=0.0, pitch=1.0) == (1.0, 1.0)


def test_each_wrist_motor_is_kept_in_minus_one_to_one():
    assert WristMix().motors(roll=1.0, pitch=1.0) == (1.0, 0.0)
    assert WristMix().motors(roll=-1.0, pitch=1.0) == (0.0, -1.0)


def test_the_split_gives_every_motor_its_axis_and_base_drives_both_base_motors():
    motors = MotorSplit(WristMix(), STRAIGHT).motors(
        {
            "base": 0.5,
            "shoulder": 0.1,
            "elbow": -0.1,
            "wrist_roll": 0.5,
            "gripper": -1.0,
            "gripper_servo": 0.25,
        }
    )
    assert list(motors) == MOTORS
    assert motors == {
        "wrist_l": 0.5,
        "wrist_r": 0.5,
        "base_1": 0.5,
        "base_2": 0.5,
        "shoulder": 0.1,
        "elbow": -0.1,
        "gripper": -1.0,
        "gripper_servo": 0.25,
    }


def test_an_invert_flips_only_its_own_motor():
    inverts = MotorInverts(wrist_l=True, wrist_r=False, base_1=False, base_2=True)
    motors = MotorSplit(WristMix(), inverts).motors({"base": 0.5, "wrist_roll": 0.5})
    assert (motors["wrist_l"], motors["wrist_r"]) == (-0.5, 0.5)
    assert (motors["base_1"], motors["base_2"]) == (0.5, -0.5)


def test_a_missing_or_non_finite_axis_counts_as_zero():
    motors = MotorSplit(WristMix(), STRAIGHT).motors(
        {"base": math.nan, "wrist_pitch": math.inf, "wrist_roll": 0.5}
    )
    assert motors == dict.fromkeys(MOTORS, 0.0) | {"wrist_l": 0.5, "wrist_r": 0.5}
