"""The arm of the URDF: the tool against a forward chain of its own, the way back, and plans."""

import importlib
import math
import random
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest
from ament_index_python.packages import get_package_share_directory

pytest.importorskip("placo")
from rover_arm_kinematics.model.arm_model import ArmModel, SolverRules  # noqa: E402
from rover_arm_kinematics.path.arm_planner import (  # noqa: E402
    ArmPlanner,
    JointRange,
    PlanRules,
    ToolMove,
    Unreachable,
)

pytestmark = pytest.mark.unit

URDF = Path(get_package_share_directory("mrt_arm_description")) / "urdf" / "mrt_arm.urdf"
LIMITS = JointRange((-1.5708, -2.0), (1.5708, 2.0))
RULES = PlanRules((0.26, 0.52), (0.52, 1.05), 0.2, math.radians(3.0), 0.002, math.radians(15.0))


@pytest.fixture(scope="module")
def model():
    return ArmModel(URDF, 0.0, SolverRules(1e-5, 60, math.radians(2.0)))


@pytest.fixture(scope="module")
def planner(model):
    return ArmPlanner(model, RULES)


def rotation(axis, angle):
    """Rodrigues: the 3x3 rotation about a unit axis."""
    x, y, z = axis
    k = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    return np.eye(3) + math.sin(angle) * k + (1.0 - math.cos(angle)) * k @ k


def chain_tool(angles):
    """The tool in the root link, from the joints of the URDF file alone."""
    joints = {j.find("child").get("link"): j for j in ET.parse(URDF).getroot().findall("joint")}
    link, rows = "tool_link", []
    while link in joints:
        rows.append(joints[link])
        link = joints[link].find("parent").get("link")
    pose = np.eye(4)
    for joint in reversed(rows):
        origin = joint.find("origin")
        roll, pitch, yaw = map(float, origin.get("rpy", "0 0 0").split())
        step = np.eye(4)
        step[:3, 3] = [float(v) for v in origin.get("xyz", "0 0 0").split()]
        step[:3, :3] = (
            rotation((0, 0, 1), yaw) @ rotation((0, 1, 0), pitch) @ rotation((1, 0, 0), roll)
        )
        if joint.get("type") in ("revolute", "continuous"):
            axis = [float(v) for v in joint.find("axis").get("xyz").split()]
            step[:3, :3] = step[:3, :3] @ rotation(axis, angles.get(joint.get("name"), 0.0))
        pose = pose @ step
    return pose[1:3, 3]


def poses(count, seed):
    """Random poses inside the limits."""
    rng = random.Random(seed)
    return [(rng.uniform(-1.57, 1.57), rng.uniform(-2.0, 2.0)) for _ in range(count)]


def test_the_tool_is_where_the_joints_of_the_urdf_put_it(model):
    for q in poses(100, seed=1):
        angles = {"shoulder_pitch_joint": q[0], "elbow_pitch_joint": q[1]}
        assert model.tool(q) == pytest.approx(chain_tool(angles), abs=1e-6)


def test_the_way_back_finds_500_random_poses(model, planner):
    for q in poses(500, seed=2):
        target = model.tool(q)
        if model.side(q) == 0:
            continue
        found = planner.goal(np.array(q), target, LIMITS)
        assert model.tool(found) == pytest.approx(target, abs=2e-5)
        assert LIMITS.holds(found)
        # the elbow keeps its side. With the arm nearly stretched or folded, 10 um of the tool are
        # many mrad
        clear = abs(math.sin(q[1] - model.straight)) > 0.2
        assert found == pytest.approx(q, abs=1e-3 if clear else 2e-2)


def test_the_zero_pose_of_the_config_is_the_arm_straight_up(model):
    elbow = -1.7657  # configs/joints/arm/calibration/zero.yaml
    angles = {"shoulder_pitch_joint": 0.0, "elbow_pitch_joint": elbow}
    tool = chain_tool(angles)
    assert tool[1] - model.shoulder[1] > model.upper  # above the elbow
    assert model.tool((0.0, elbow)) == pytest.approx(tool, abs=1e-6)


def test_the_wrist_pitch_moves_the_tool(model):
    before = model.tool((0.2, 0.4))
    model.set_wrist_pitch(0.5)
    angles = {"shoulder_pitch_joint": 0.2, "elbow_pitch_joint": 0.4, "wrist_pitch_joint": 0.5}
    try:
        assert model.tool((0.2, 0.4)) == pytest.approx(chain_tool(angles), abs=1e-6)
        assert not np.allclose(model.tool((0.2, 0.4)), before)
    finally:
        model.set_wrist_pitch(0.0)


# -- plans --------------------------------------------------------------------------------------


@pytest.mark.parametrize("straight", (True, False))
def test_a_plan_ends_with_the_tool_at_the_target(model, planner, straight):
    start = np.array((0.1, 0.3))
    target = model.tool(start) + np.array([0.08, -0.06])
    plan = planner.plan(start, ToolMove(tuple(target), 0.05, straight), LIMITS)
    assert plan.sample(0.0)[0] == pytest.approx(start)
    assert model.tool(plan.sample(plan.duration)[0]) == pytest.approx(target, abs=2e-5)
    assert plan.duration >= 0.1 / 0.05


def test_a_straight_plan_stays_on_its_line(model, planner):
    start = np.array((0.1, 0.3))
    first = model.tool(start)
    way = np.array([0.1, -0.1])
    plan = planner.plan(start, ToolMove(tuple(first + way), 0.05, True), LIMITS)
    normal = np.array([-way[1], way[0]]) / np.linalg.norm(way)
    for t in np.linspace(0.0, plan.duration, 200):
        assert abs(normal @ (model.tool(plan.sample(t)[0]) - first)) < 1e-4


@pytest.mark.parametrize(
    "where, why", (("far", "out of reach"), ("behind", "joint limits"), ("inside", "out of reach"))
)
def test_a_target_the_arm_cannot_have_is_refused_with_the_reason(model, planner, where, why):
    near, far = model.reach
    target = {
        "far": model.shoulder + np.array([0.0, far + 0.01]),
        "behind": model.shoulder + np.array([0.0, -0.98 * far]),
        "inside": model.shoulder + np.array([0.0, 0.5 * near]),
    }[where]
    with pytest.raises(Unreachable, match=why):
        planner.plan((0.1, 0.3), ToolMove(tuple(target), 0.05, False), LIMITS)


def test_a_joint_a_little_outside_its_limits_may_come_back_and_a_far_one_not(model, planner):
    target = tuple(model.tool((1.2, 0.5)))
    assert planner.plan((1.5908, 0.5), ToolMove(target, 0.05, False), LIMITS).duration > 0.0
    with pytest.raises(Unreachable, match="outside its joint limits"):
        planner.plan((1.7, 0.5), ToolMove(target, 0.05, False), LIMITS)


def test_limits_that_are_tighter_refuse_what_the_wider_ones_take(model, planner):
    move = ToolMove(tuple(model.tool((0.1, 1.5))), 0.05, False)
    assert planner.plan((0.1, 1.0), move, LIMITS)
    tight = JointRange((-1.5708, -0.5), (1.5708, 1.2))
    with pytest.raises(Unreachable, match="joint limits"):
        planner.plan((0.1, 1.0), move, tight)


def test_a_straight_line_that_turns_the_elbow_over_is_refused(model, planner):
    start = np.array((0.0, model.straight + 0.5))
    other = model.tool((0.0, model.straight - 0.3))
    tight = JointRange((-1.5708, -3.0), (1.5708, model.straight - 0.1))
    with pytest.raises(Unreachable):
        planner.plan(start, ToolMove(tuple(other), 0.05, True), tight)


def test_the_solver_gives_nothing_for_a_target_out_of_reach(model):
    target = model.shoulder + np.array([0.0, 2.0 * model.reach[1]])
    assert model.solve(target, (0.1, 0.3)) is None


def test_a_straight_line_to_the_other_side_of_the_elbow_is_refused(model, planner, monkeypatch):
    goal = np.array((0.0, model.straight - 0.3))
    monkeypatch.setattr(planner, "goal", lambda *_: goal)
    with pytest.raises(Unreachable, match="bend the other way"):
        planner.plan((0.0, model.straight + 0.5), ToolMove((0.0, 0.0), 0.05, True), LIMITS)


def test_a_straight_line_can_start_with_the_arm_stretched(model, planner):
    target = model.tool((0.3, model.straight + 0.6))
    plan = planner.plan((0.2, model.straight), ToolMove(tuple(target), 0.05, True), LIMITS)
    assert model.tool(plan.sample(plan.duration)[0]) == pytest.approx(target, abs=2e-5)


def test_a_straight_line_without_a_solution_on_the_way_is_refused(model, planner, monkeypatch):
    goal = np.array((0.3, model.straight + 0.9))
    monkeypatch.setattr(planner, "goal", lambda *_: goal)
    monkeypatch.setattr(model, "solve", lambda *_: None)
    with pytest.raises(Unreachable, match="leaves the reach"):
        planner.plan((0.1, model.straight + 0.5), ToolMove((0.0, 0.0), 0.05, True), LIMITS)


def test_a_straight_line_that_crosses_a_limit_is_refused(model, planner, monkeypatch):
    goal = np.array((0.3, model.straight + 0.9))
    monkeypatch.setattr(planner, "goal", lambda *_: goal)
    limits = JointRange((-1.5708, -3.0), (0.2, 3.0))
    with pytest.raises(Unreachable, match="crosses a joint limit"):
        planner.plan((0.1, model.straight + 0.5), ToolMove((0.0, 0.0), 0.05, True), limits)


def test_a_computer_without_placo_is_told_how_to_install_it(monkeypatch):
    name = "rover_arm_kinematics.model.arm_model"
    monkeypatch.setitem(sys.modules, "placo", None)
    monkeypatch.delitem(sys.modules, name)
    with pytest.raises(ModuleNotFoundError, match="pip install placo"):
        importlib.import_module(name)
