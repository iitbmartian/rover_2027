"""The contract, the parameter files, and the loop closed over the real topics."""

from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rover_actuators.mock_adapter_node import MockAdapterNode
from rover_drive_adapter.joints.joint_names import DRIVE_JOINTS, JOINTS
from rover_drive_control.estop_node import EstopNode
from rover_drive_control.pid import GAIN_FIELDS
from rover_drive_control.swerve_kinematics_node import SwerveKinematicsNode
from rover_drive_control.wheel_controller_node import WheelControllerNode
from rover_drive_control.wheel_odometry_node import WheelOdometryNode
from rover_test_utils import (
    Probe,
    contract_problems,
    load_contract,
    unknown_parameters,
    wait_for,
    yaml_parameters,
)

pytestmark = pytest.mark.ros

SHARE = Path(get_package_share_directory("rover_drive_control"))
NODES = (SwerveKinematicsNode, WheelControllerNode, WheelOdometryNode, EstopNode)
ADAPTERS = Path(get_package_share_directory("rover_actuators"))


def mock_parameters(name):
    out = {}
    for path in (SHARE / "config" / "mobility.yaml", ADAPTERS / "config" / "mock.yaml"):
        out.update(yaml_parameters(path, name))
    return out


@pytest.mark.parametrize("make", NODES)
def test_every_key_of_the_parameter_files_is_declared(ros, make):
    node = make()
    try:
        params = mock_parameters(node.get_name())
        known = {f"{p}.{f}" for p in ("steer", "drive", *JOINTS) for f in GAIN_FIELDS}
        assert params
        assert [n for n in unknown_parameters(node, params) if n not in known] == []
    finally:
        node.destroy_node()


def test_every_parameter_file_block_belongs_to_a_node():
    names = {"swerve_kinematics", "wheel_controller", "wheel_odometry", "mock_adapter", "estop"}
    for path in (SHARE / "config" / "mobility.yaml", ADAPTERS / "config" / "mock.yaml"):
        assert set(yaml.safe_load(path.read_text())) <= names


def test_the_nodes_match_the_contract_and_drive_the_mock(ros):
    from rclpy.parameter import Parameter

    watcher = Probe("watcher")
    controller = WheelControllerNode(parameter_overrides=[Parameter("auto_arm", value=True)])
    nodes = [SwerveKinematicsNode(), controller, WheelOdometryNode(), MockAdapterNode()]
    publisher = watcher.create_publisher(TwistStamped, "cmd_vel", 10)

    def send():
        msg = TwistStamped()
        msg.twist.linear.x = 0.5
        publisher.publish(msg)

    watcher.create_timer(0.05, send)
    watcher.listen("mobility/wheel_odom", Odometry)
    with ros.running(watcher, *nodes):
        contract = load_contract(SHARE / "contract.yaml")
        names = [n.get_name() for n in nodes[:3]]  # the mock adapter is the neighbour
        assert contract_problems(watcher, contract, names, timeout=10) == []

        def moving():
            odom = watcher.messages("mobility/wheel_odom", last=1)
            return odom and odom[0].twist.twist.linear.x == pytest.approx(0.5, abs=0.05)

        wait_for(moving, 20, "the mock rover to reach 0.5 m/s")
        assert controller.state == "running"
        assert all(controller.last_u[j] > 0.0 for j in DRIVE_JOINTS)
