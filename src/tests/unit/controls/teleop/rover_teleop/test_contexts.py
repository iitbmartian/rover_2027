"""The drive and arm contexts: what each defines, and that neither holds a name or a limit."""

import pytest
from rover_teleop.arm.arm_context import ArmContext
from rover_teleop.mapping.drive_context import DriveContext

pytestmark = pytest.mark.unit


def test_the_drive_context_has_the_gains_of_the_roles_mobility_may_name():
    context = DriveContext.make()
    assert context.name == "drive"
    assert set(context.gains) == {"speed", "yaw", "spin", "aim"}
    assert context.gain("none").limit == ""


def test_the_gains_of_the_drive_read_their_top_value_from_the_shared_limits():
    gains = DriveContext.make().gains
    assert [gains[r].limit for r in ("speed", "yaw", "spin")] == [
        "max_speed",
        "max_yaw_rate",
        "max_spin_rate",
    ]
    assert gains["aim"].jog and gains["aim"].limit == "max_steer_rate"


def test_the_arm_context_has_one_gain_for_each_joint_of_the_table():
    context = ArmContext.make()
    assert context.name == "arm"
    assert set(context.gains) == {joint.name for joint in ArmContext.JOINTS}
    assert all(gain.scaled and gain.limit == f"top_{name}" for name, gain in context.gains.items())


def test_every_arm_command_topic_of_the_contracts_is_covered():
    topics = {joint.topic for joint in ArmContext.JOINTS}
    assert topics == {"wrist_topic", "base_topic", "gripper_topic", "joint_topic"}


def test_the_fields_are_those_of_the_messages():
    fields = {(joint.topic, joint.field) for joint in ArmContext.JOINTS}
    assert fields == {
        ("wrist_topic", "vel_l"),
        ("wrist_topic", "vel_r"),
        ("base_topic", "velocity"),
        ("base_topic", "velocity_2"),
        ("gripper_topic", "motor"),
        ("gripper_topic", "servo"),
        ("joint_topic", "vel1"),
        ("joint_topic", "vel2"),
    }


def test_only_the_servo_is_a_position():
    assert [j.name for j in ArmContext.JOINTS if j.position] == ["gripper_servo"]
