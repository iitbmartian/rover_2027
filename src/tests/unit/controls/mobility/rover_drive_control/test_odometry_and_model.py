"""The pose integration and the names and signs of the model joints."""

import math

import pytest
from rover_drive_adapter.messages.joint_state_msg import JointStateMsg
from rover_drive_control.model.model_joint_map import ModelJointMap
from rover_drive_control.odometry.pose_integrator import Pose, PoseIntegrator
from rover_drive_kinematics.geometry.geometry_loader import GeometryLoader
from sensor_msgs.msg import JointState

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


def joints():
    geometry = GeometryLoader.load(GeometryLoader.default_path())
    return ModelJointMap(geometry, {"FLS_joint": 0.1})


def state_of(model):
    names, positions, velocities = model.state()
    return {n: (p, v) for n, p, v in zip(names, positions, velocities, strict=True)}


def test_wheel_joints_take_the_model_names_and_signs():
    model = joints()
    # as model_joints hears it on mobility/joint_states
    msg = JointStateMsg.mirror(
        JointState().header.stamp,
        ["fl_steer", "br_drive"],
        {"fl_steer": 0.5},
        {"br_drive": 1.0},
        {"br_drive": 2.0},
    )
    position, velocity, _ = JointStateMsg.to_dicts(msg)
    model.take_wheels(position, velocity)
    state = state_of(model)
    assert state["FLE_joint"] == (-0.5, 0.0)  # steer_sign -1
    assert state["BRD_joint"] == (-1.0, -2.0)  # drive_sign -1
    assert state["FLS_joint"] == (0.1, 0.0) and len(state) == 9


def test_only_the_listed_suspension_joints_are_taken():
    model = joints()
    model.take_suspension({"FLS_joint": 0.2, "FLE_joint": 9.0, "other": 1.0}, {})
    state = state_of(model)
    assert state["FLS_joint"][0] == 0.2 and state["FLE_joint"][0] == 0.0 and "other" not in state
