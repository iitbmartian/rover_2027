"""The pose integration and the body motion of a joint_states message."""

import math

import pytest
from rover_drive_control.odometry.body_motion import BodyMotion
from rover_drive_control.odometry.pose_integrator import Pose, PoseIntegrator
from rover_drive_joints.joint_names import DRIVE_JOINTS, STEER_JOINTS
from rover_drive_kinematics.geometry.geometry_loader import GeometryLoader

pytestmark = pytest.mark.unit


def test_a_turn_of_a_quarter_changes_the_direction_of_travel():
    odometry = PoseIntegrator(max_gap=10.0)
    odometry.advance(0.0, 0.0, 0.0, 0.0)
    odometry.advance(0.0, 0.0, math.pi / 2, 1.0)
    pose = odometry.advance(1.0, 0.0, 0.0, 3.0)
    assert (pose.x, pose.y) == pytest.approx((0.0, 2.0))


def test_a_long_gap_is_not_integrated():
    odometry = PoseIntegrator(max_gap=0.5)
    odometry.advance(1.0, 0.0, 0.0, 0.0)
    assert odometry.advance(1.0, 0.0, 0.0, 2.0) == Pose()


@pytest.mark.parametrize("gap", [0.0, math.nan, math.inf])
def test_a_bad_gap_is_refused_by_name(gap):
    with pytest.raises(ValueError, match="max_integration_gap"):
        PoseIntegrator(gap)


GEOMETRY = GeometryLoader.load(GeometryLoader.default_path())
STRAIGHT = (dict.fromkeys(STEER_JOINTS, 0.0), dict.fromkeys(DRIVE_JOINTS, 2.0))


def test_all_eight_joints_give_a_body_motion():
    vx, vy, wz = BodyMotion(GEOMETRY).of(*STRAIGHT)
    assert vx > 0.0 and vy == pytest.approx(0.0, abs=1e-9) and wz == pytest.approx(0.0, abs=1e-9)


@pytest.mark.parametrize("missing", DRIVE_JOINTS)
def test_a_missing_drive_joint_gives_no_motion_rather_than_a_fit_of_three_wheels(missing):
    positions, speeds = STRAIGHT
    assert (
        BodyMotion(GEOMETRY).of(positions, {j: v for j, v in speeds.items() if j != missing})
        is None
    )


def test_a_missing_steering_angle_gives_no_motion():
    positions, speeds = STRAIGHT
    assert (
        BodyMotion(GEOMETRY).of({k: v for k, v in positions.items() if k != "fl_steer"}, speeds)
        is None
    )


def test_the_pose_does_not_advance_over_messages_with_a_missing_drive_joint():
    motion = BodyMotion(GEOMETRY)
    odometry = PoseIntegrator(max_gap=0.5)
    positions, speeds = STRAIGHT
    odometry.advance(*motion.of(positions, speeds), 0.0)
    pose = odometry.advance(*motion.of(positions, speeds), 0.1)
    for _ in range(3):  # the node publishes nothing for these, and does not integrate
        assert motion.of(positions, {"fl_drive": 2.0, "fr_drive": 2.0, "bl_drive": 2.0}) is None
    assert odometry.pose == pose


def test_after_a_short_gap_the_next_message_integrates_the_gap_at_its_own_speed():
    # joint_states that skipped 0.3 s (below max_integration_gap) are bridged at the speed that came
    motion = BodyMotion(GEOMETRY)
    odometry = PoseIntegrator(max_gap=0.5)
    positions, speeds = STRAIGHT
    odometry.advance(*motion.of(positions, speeds), 0.0)
    vx = motion.of(positions, speeds)[0]
    assert odometry.advance(*motion.of(positions, speeds), 0.3).x == pytest.approx(vx * 0.3)


def test_after_a_long_gap_the_pose_does_not_jump():
    motion = BodyMotion(GEOMETRY)
    odometry = PoseIntegrator(max_gap=0.5)
    positions, speeds = STRAIGHT
    odometry.advance(*motion.of(positions, speeds), 0.0)
    assert odometry.advance(*motion.of(positions, speeds), 3.0) == Pose()
