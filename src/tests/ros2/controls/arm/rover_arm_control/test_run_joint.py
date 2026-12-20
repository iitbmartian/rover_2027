"""arm/run_joint on the real arm_joint_control and arm_joints with a fake arm."""

import math

import pytest
from arm_controls_rig import ArmControlsRig
from rover_fakes.arm.fake_odrive import IDLE
from rover_msgs.action import ArmJointRun
from rover_test_utils import settle, wait_for

pytestmark = pytest.mark.ros

ACTION = (ArmJointRun, "arm/run_joint")


@pytest.fixture
def rig(ros):
    made = ArmControlsRig(ik=False)
    with ros.running(*made.nodes()):
        yield made


def goal(**values):
    return ArmJointRun.Goal(**{"joint": "shoulder", "seconds": 2.0, **values})


def running(rig, **values):
    """A run that moves its joint: the goal handle and the future of its result."""
    handle, future = rig.send(*ACTION, goal(**values))
    wait_for(lambda: rig.arm.drives["shoulder"].turn_rate > 0.0, 5.0, "the motion")
    return handle, future


@pytest.mark.limit(40)
def test_a_speed_runs_one_joint_for_its_time_without_a_zero(rig):
    wait_for(lambda: rig.reason("shoulder") == "no zero", 10.0, "the health")
    rig.arm_mode("joint")
    settle(0.3)
    drive = rig.arm.drives["shoulder"]
    start = drive.turns
    result = rig.call(*ACTION, goal(speed=0.2), 10.0)
    assert (result.success, result.message) == (True, "done")
    # 2 s at 0.2 rad/s, less the two ramps of 0.4 s each
    assert drive.turns - start == pytest.approx(0.32 * 100.0 / (2.0 * math.pi), rel=0.05)
    assert rig.arm.drives["elbow"].state == IDLE
    assert math.isnan(rig.feedback[-1].position) and rig.feedback[-1].remaining < 0.1
    wait_for(lambda: drive.state == IDLE, 3.0, "the rest")


@pytest.mark.limit(40)
def test_an_angle_is_reached_and_held_for_the_rest_of_the_time(rig):
    rig.ready("joint")
    result = rig.call(*ACTION, goal(angle=[0.1], speed=0.2, seconds=3.0), 10.0)
    assert result.success, result.message
    assert rig.angles()["shoulder"] == pytest.approx(0.1, abs=2e-3)


@pytest.mark.limit(40)
def test_a_cancel_brings_the_joint_to_rest(rig):
    rig.ready("joint")
    handle, future = running(rig, speed=0.3, seconds=20.0)
    handle.cancel_goal_async()
    result = rig.result(future, 3.0)
    assert (result.success, result.message) == (False, "cancelled")
    assert future.result().status == 5  # CANCELED
    wait_for(lambda: rig.arm.drives["shoulder"].turn_rate == 0.0, 1.0, "the stop")


@pytest.mark.limit(40)
@pytest.mark.parametrize("what, why", (("stick", "stick"), ("brake", "brake"), ("mode", "ik")))
def test_the_stick_the_brake_and_another_mode_end_a_run(rig, what, why):
    rig.ready("joint")
    _, future = running(rig, speed=0.3, seconds=20.0)
    if what == "stick":
        rig.jog = {"elbow": 0.2}
    elif what == "brake":
        rig.brake(True)
    else:
        rig.arm_mode("ik")
    result = rig.result(future, 2.0)
    assert not result.success and why in result.message
    wait_for(lambda: rig.arm.drives["shoulder"].turn_rate == 0.0, 1.0, "the stop")


@pytest.mark.limit(40)
def test_a_joint_fault_ends_a_run_with_its_reason_and_the_next_run_starts(rig):
    rig.ready("joint")
    _, future = running(rig, speed=0.3, seconds=20.0)
    rig.arm.drives["shoulder"].fail(0x40)
    result = rig.result(future, 2.0)
    assert not result.success and "0x40" in result.message
    again = rig.call(*ACTION, goal(speed=0.2, seconds=1.0), 10.0)
    assert again.success, again.message


@pytest.mark.limit(40)
def test_a_second_goal_and_a_goal_at_the_wrong_moment_are_answered_at_once(rig):
    rig.ready("ik")
    assert "not joint" in rig.call(*ACTION, goal(speed=0.1), 2.0).message
    rig.arm_mode("joint")
    settle(0.3)
    assert "no joint" in rig.call(*ACTION, goal(joint="wrist", speed=0.1), 2.0).message
    rig.jog = {"base": 1.0}
    settle(0.2)
    assert "stick" in rig.call(*ACTION, goal(speed=0.1), 2.0).message
    rig.jog = {}
    settle(1.0)
    _, future = running(rig, speed=0.3, seconds=2.0)
    assert "another goal" in rig.call(*ACTION, goal(speed=0.1), 2.0).message
    assert rig.result(future, 5.0).success
    rig.brake(True)
    settle(0.3)
    assert "brake" in rig.call(*ACTION, goal(speed=0.1), 2.0).message
