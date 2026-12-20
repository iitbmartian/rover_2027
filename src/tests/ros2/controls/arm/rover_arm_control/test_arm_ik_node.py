"""arm/move on the real arm_ik, arm_joint_control and arm_joints with a fake arm."""

import math
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from rclpy.parameter import Parameter

pytest.importorskip("placo")
from arm_controls_rig import ArmControlsRig  # noqa: E402
from rover_arm_kinematics.model.arm_model import ArmModel, SolverRules  # noqa: E402
from rover_msgs.action import ArmMove  # noqa: E402
from rover_test_utils import settle, wait_for  # noqa: E402

pytestmark = pytest.mark.ros

ACTION = (ArmMove, "arm/move")
START = {"shoulder": 0.1, "elbow": 0.4}
URDF = Path(get_package_share_directory("mrt_arm_description")) / "urdf" / "mrt_arm.urdf"


@pytest.fixture(scope="module")
def model():
    return ArmModel(URDF, 0.0, SolverRules(1e-5, 60, 0.035))


@pytest.fixture
def rig(ros):
    made = ArmControlsRig()
    made.jog = None
    with ros.running(*made.nodes()):
        made.ready("ik", **START)
        yield made


def goal(model, y=0.0, z=0.0, **values):
    """A goal so far from where the tool stands at START."""
    tool = model.tool(tuple(START.values()))
    return ArmMove.Goal(y=float(tool[0]) + y, z=float(tool[1]) + z, **values)


def moving(rig, wanted):
    """A move that is on its way: the goal handle and the future of its result."""
    handle, future = rig.send(*ACTION, wanted)
    wait_for(lambda: rig.arm.drives["elbow"].turn_rate != 0.0, 8.0, "the motion")
    settle(0.3)
    return handle, future


@pytest.mark.limit(60)
@pytest.mark.parametrize("straight", (True, False))
def test_the_tool_arrives(rig, model, straight):
    wanted = goal(model, 0.06, -0.05, straight=straight, speed=0.1)
    result = rig.call(*ACTION, wanted, 20.0)
    assert (result.success, result.message) == (True, "done")
    assert result.duration > 0.5
    wait_for(
        lambda: model.tool((rig.angles()["shoulder"], rig.angles()["elbow"]))
        == pytest.approx((wanted.y, wanted.z), abs=1e-3),
        2.0,
        "the tool",
    )
    last = rig.feedback[-1]
    assert (last.y, last.z) == pytest.approx((wanted.y, wanted.z), abs=0.01)


@pytest.mark.limit(40)
def test_a_check_plans_and_moves_nothing_in_any_mode(rig, model):
    rig.arm_mode("joint")
    settle(0.3)
    result = rig.call(*ACTION, goal(model, 0.05, check_only=True), 10.0)
    assert result.success and result.duration > 0.0
    refused = rig.call(*ACTION, goal(model, 5.0, check_only=True), 10.0)
    assert not refused.success and "out of reach" in refused.message
    assert all(d.state == 1 for d in rig.arm.drives.values())


@pytest.mark.limit(40)
def test_a_goal_that_may_not_run_says_why_and_moves_nothing(rig, model):
    assert "out of reach" in rig.call(*ACTION, goal(model, 5.0), 5.0).message
    assert "not a number" in rig.call(*ACTION, goal(model, math.nan), 5.0).message
    rig.arm_mode("joint")
    settle(0.3)
    assert "not ik" in rig.call(*ACTION, goal(model, 0.05), 5.0).message
    rig.arm_mode("ik")
    rig.brake(True)
    settle(0.3)
    assert "brake" in rig.call(*ACTION, goal(model, 0.05), 5.0).message
    rig.brake(False)
    rig.arm.silent.add("elbow")
    settle(0.8)
    assert "the elbow has no angle" in rig.call(*ACTION, goal(model, 0.05), 5.0).message
    assert all(d.state == 1 for d in rig.arm.drives.values())


@pytest.mark.limit(60)
@pytest.mark.parametrize(
    "what, why",
    (
        ("brake", "brake"),
        ("mode", "joint"),
        ("silent", "elbow"),
        ("fault", "0x40"),
        ("stuck", "fo"),
    ),
)
def test_a_move_ends_in_a_stop_of_both_joints(rig, model, what, why):
    _, future = moving(rig, goal(model, 0.25, -0.2))
    drive = rig.arm.drives["elbow"]
    if what == "brake":
        rig.brake(True)
    elif what == "mode":
        rig.arm_mode("joint")
    elif what == "silent":
        rig.arm.silent.add("elbow")
    elif what == "fault":
        drive.fail(0x40)
    else:
        drive.stuck = True
    result = rig.result(future, 5.0)
    assert not result.success and why in result.message, result.message
    wait_for(lambda: all(d.turn_rate == 0.0 for d in rig.arm.drives.values()), 1.5, "the stop")
    wait_for(lambda: all(d.state == 1 for d in rig.arm.drives.values()), 5.0, "the rest")


@pytest.mark.limit(60)
def test_a_cancel_slows_down_and_the_next_move_starts_from_there(rig, model):
    handle, future = moving(rig, goal(model, 0.25, -0.2))
    handle.cancel_goal_async()
    result = rig.result(future, 3.0)
    assert (result.success, result.message) == (False, "cancelled")
    settle(0.5)
    again = rig.call(*ACTION, goal(model, speed=0.2), 20.0)
    assert again.success, again.message


@pytest.mark.limit(60)
def test_a_limit_changed_live_counts_for_the_next_plan(rig, model):
    wanted = goal(model, 0.1, -0.1, check_only=True)
    assert rig.call(*ACTION, wanted, 10.0).success
    (done,) = rig.joints.set_parameters([Parameter("joints.elbow.upper", value=0.41)])
    assert done.successful
    settle(0.4)
    first = rig.call(*ACTION, wanted, 10.0)
    (done,) = rig.joints.set_parameters([Parameter("joints.elbow.lower", value=0.39)])
    settle(0.4)
    second = rig.call(*ACTION, wanted, 10.0)
    assert not (first.success and second.success)
    assert "joint limits" in second.message


@pytest.mark.limit(60)
def test_a_speed_changed_live_counts_for_the_next_plan(rig, model):
    wanted = goal(model, 0.1, -0.1, check_only=True)
    slow = rig.call(*ACTION, wanted, 10.0).duration
    (done,) = rig.ik.set_parameters([Parameter("tool.speed", value=0.15)])
    assert done.successful
    assert rig.call(*ACTION, wanted, 10.0).duration < 0.8 * slow
