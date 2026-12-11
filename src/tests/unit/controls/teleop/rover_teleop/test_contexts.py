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


def test_the_arm_context_has_the_axes_of_the_arm_jog_message_and_no_gain():
    context = ArmContext.make()
    assert context.name == "arm"
    assert context.gains == {}
    assert ArmContext.AXES == (
        "base",
        "shoulder",
        "elbow",
        "wrist_pitch",
        "wrist_roll",
        "gripper",
        "gripper_servo",
    )
