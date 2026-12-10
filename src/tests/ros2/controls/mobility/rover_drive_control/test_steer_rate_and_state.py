"""The steering rate topic, the drive state, the model joints and the package's launch file."""

import importlib.util
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from rover_drive_control.loops.wheel_controller_node import WheelControllerNode
from rover_drive_control.model.model_joints_node import ModelJointsNode
from rover_drive_control.settings import PackageFiles
from rover_drive_control.steering.swerve_kinematics_node import SwerveKinematicsNode
from rover_msgs.msg import DriveState
from rover_node_kit.node.qos import LATCHED
from rover_test_utils import Probe, wait_for
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String
from test_nodes import build

pytestmark = pytest.mark.ros


def test_the_steering_rate_topic_moves_the_aim(ros):
    node = build(SwerveKinematicsNode, mode="explicit", estop_timeout=0.0)
    probe = Probe("rate_sender")
    publisher = probe.create_publisher(Float64, "mobility/steer_rate_cmd", 10)
    probe.create_timer(0.05, lambda: publisher.publish(Float64(data=0.5)))
    with ros.running(probe, node):
        wait_for(lambda: node.solver.aim > 0.2, 10, "the aim to move")


def test_the_drive_state_says_what_and_why_and_is_latched(ros):
    node = build(WheelControllerNode, estop_timeout=0.0)
    probe = Probe("state_reader")
    mode = probe.create_publisher(String, "mobility/steer_mode", LATCHED)
    mode.publish(String(data="crab"))
    probe.listen("mobility/state", DriveState, LATCHED)

    def last():
        found = probe.messages("mobility/state", last=1)
        return found[0] if found else None

    with ros.running(probe, node):
        wait_for(lambda: last() and last().steer_mode == "crab", 10, "a drive state")
        state = last()
        # no feedback yet from any wheel
        assert (state.state, state.estop) == (DriveState.FEEDBACK_STALE, False)
        assert state.reason.startswith("no wheel has fresh feedback, effort cut; fl: no feedback")


def test_model_joints_publishes_the_model_names(ros):
    node = ModelJointsNode(cli_args=PackageFiles().cli_args("model_joints"))
    probe = Probe("model_reader")
    probe.listen("joint_states", JointState)
    publisher = probe.create_publisher(JointState, "mobility/joint_states", 10)
    msg = JointState(name=["fl_steer"], position=[0.5])
    probe.create_timer(0.05, lambda: publisher.publish(msg))
    with ros.running(probe, node):
        wait_for(lambda: probe.count("joint_states") > 0, 10, "joint_states")
        out = probe.messages("joint_states", last=1)[0]
    assert dict(zip(out.name, out.position, strict=True))["FLE_joint"] == -0.5


def test_mobility_nodes_launch_takes_the_drive_nodes_and_the_stack_arguments():
    path = Path(get_package_share_directory("rover_drive_control")) / "launch"
    spec = importlib.util.spec_from_file_location("nodes", path / "mobility_nodes.launch.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    arguments = [e for e in module.generate_launch_description().entities if hasattr(e, "name")]
    assert {a.name for a in arguments} >= {"nodes", "model", "params", "names", "use_sim_time"}
    nodes = {
        "swerve_kinematics",
        "wheel_controller",
        "wheel_odometry",
        "model_joints",
        "mobility_health",
        "autotune",
    }
    assert set(module.NODE_FILES) == nodes
