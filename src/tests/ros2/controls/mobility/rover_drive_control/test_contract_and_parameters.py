"""The contract, the parameter files, and the loop closed over the real topics."""

from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rover_configs import ConfigFiles
from rover_drive_control.boards.wheel_boards_node import WheelBoardsNode
from rover_drive_control.health.mobility_health_node import MobilityHealthNode
from rover_drive_control.loops.wheel_controller_node import WheelControllerNode
from rover_drive_control.model.model_joints_node import ModelJointsNode
from rover_drive_control.odometry.wheel_odometry_node import WheelOdometryNode
from rover_drive_control.pid.pid_gains import GAIN_FIELDS
from rover_drive_control.settings import NAMES_FILE, NODE_FILES, PackageFiles
from rover_drive_control.steering.swerve_kinematics_node import SwerveKinematicsNode
from rover_drive_joints.joint_names import DRIVE_JOINTS, JOINTS
from rover_fakes.mock.mock_adapter_node import MockAdapterNode
from rover_test_utils import (
    Probe,
    contract_problems,
    file_overrides,
    load_contract,
    unknown_parameters,
    wait_for,
    yaml_parameters,
)

pytestmark = pytest.mark.ros

SHARE = Path(get_package_share_directory("rover_drive_control"))
NODES = {
    "swerve_kinematics": SwerveKinematicsNode,
    "wheel_controller": WheelControllerNode,
    "wheel_odometry": WheelOdometryNode,
    "model_joints": ModelJointsNode,
    "mobility_health": MobilityHealthNode,
}


def mock_parameters(name):
    out = {}
    mock = Path(get_package_share_directory("rover_fakes")) / "config" / "mock_drive.yaml"
    for path in (PackageFiles().node_file(name), mock):
        out.update(yaml_parameters(path, name))
    return out


def build(name, *overrides):
    args = PackageFiles().cli_args(name)
    return NODES[name](cli_args=args, parameter_overrides=list(overrides))


@pytest.mark.parametrize("name", list(NODES))
def test_every_key_of_the_parameter_files_is_declared(ros, name):
    node = build(name)
    try:
        params = mock_parameters(name)
        known = {f"{p}.{f}" for p in ("steer", "drive", *JOINTS) for f in GAIN_FIELDS}
        assert params
        assert [n for n in unknown_parameters(node, params) if n not in known] == []
    finally:
        node.destroy_node()


@pytest.mark.parametrize("name,file", list(NODE_FILES.items()))
def test_each_parameter_file_holds_the_block_of_its_node(name, file):
    # steering, loops, odometry, health and model, in configs/mobility/nodes/
    path = PackageFiles().node_file(name)
    assert Path(path).name == Path(file).name
    assert list(yaml.safe_load(Path(path).read_text())) == [name]


def test_names_yaml_names_every_node():
    names = yaml.safe_load(ConfigFiles().path(NAMES_FILE).read_text())
    assert set(names) == set(NODES)


def test_the_nodes_match_the_contract_and_drive_the_mock(ros):
    watcher = Probe("watcher")
    controller = build("wheel_controller")
    settings = Path(get_package_share_directory("rover_fakes")) / "config" / "mock_drive.yaml"
    mock = MockAdapterNode(parameter_overrides=file_overrides("mock_adapter", settings))
    boards = WheelBoardsNode(parameter_overrides=file_overrides("wheel_boards", settings))
    nodes = [
        build("swerve_kinematics"),
        controller,
        build("wheel_odometry"),
        build("mobility_health"),
        boards,
        mock,
    ]
    publisher = watcher.create_publisher(TwistStamped, "cmd_vel", 10)

    def send():
        msg = TwistStamped()
        msg.twist.linear.x = 0.5
        publisher.publish(msg)

    watcher.create_timer(0.05, send)
    watcher.listen("mobility/wheel_odom", Odometry)
    with ros.running(watcher, *nodes):
        contract = load_contract(SHARE / "contract.yaml", on=("health",))
        names = [n.get_name() for n in nodes[:4]]  # the mock adapter is the neighbour
        assert contract_problems(watcher, contract, names, timeout=10) == []

        def moving():
            odom = watcher.messages("mobility/wheel_odom", last=1)
            return odom and odom[0].twist.twist.linear.x == pytest.approx(0.5, abs=0.05)

        wait_for(moving, 20, "the mock rover to reach 0.5 m/s")
        assert controller.state == "running"
        assert all(controller.last_u[j] > 0.0 for j in DRIVE_JOINTS)
