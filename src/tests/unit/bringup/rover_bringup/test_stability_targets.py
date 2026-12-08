"""How the stability suite reads the drive stack's setpoints, and which modes it drives."""

import math

import pytest
from rover_drive_adapter.joints.joint_names import JOINTS
from rover_drive_adapter.messages.joint_state_msg import JointStateMsg
from rover_drive_kinematics.geometry.geometry_loader import GeometryLoader
from rover_drive_kinematics.swerve.swerve_limits import MODES
from rover_tests.stability_test import SUITES, joint_targets
from sensor_msgs.msg import JointState

pytestmark = pytest.mark.unit

STATIONS = GeometryLoader.load(GeometryLoader.default_path()).stations


def setpoints(angles, speeds):
    stamp = JointState().header.stamp
    return JointStateMsg.make(
        stamp, JOINTS, position=angles + [math.nan] * 4, velocity=[0.0] * 4 + speeds
    )


def test_setpoints_get_each_joints_sign():
    steer, wheel = joint_targets(setpoints([0.1, 0.2, 0.3, 0.4], [1.0, 2.0, 3.0, 4.0]), STATIONS)
    # every steering joint turns right when positive, the back right wheel joint is mirrored
    assert steer == pytest.approx([-0.1, -0.2, -0.3, -0.4])
    assert wheel == pytest.approx([1.0, 2.0, 3.0, -4.0])


def test_setpoints_missing_a_wheel_are_not_used():
    assert joint_targets(setpoints([0.1, math.nan, 0.3, 0.4], [1.0] * 4), STATIONS) is None


def test_every_scenario_uses_a_mode_of_the_drive_stack():
    scenarios = [s for suite in SUITES.values() for s in suite]
    assert {s["mode"] for s in scenarios} == set(MODES)
    assert (len(SUITES["flat"]), len(SUITES["obstacle"])) == (20, 3)
