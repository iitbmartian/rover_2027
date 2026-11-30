"""The running nodes match contract.yaml, and every key of rover_control.yaml is declared."""

from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from rover_gazebo.control_node import ExplicitPidControlNode
from rover_gazebo.gazebo_adapter_node import GazeboAdapterNode
from rover_gazebo.gt_odom_tf import GtOdomTfNode
from rover_gazebo.rocker_coupling_node import RockerCouplingNode
from rover_gazebo.rover_kinematics_node import RoverKinematicsNode
from rover_ros_utils.qos import LATCHED
from rover_test_utils import (
    Probe,
    contract_problems,
    load_contract,
    unknown_parameters,
    yaml_parameters,
)
from std_msgs.msg import String

pytestmark = pytest.mark.ros

SHARE = Path(get_package_share_directory("rover_gazebo"))
NODES = [RoverKinematicsNode, ExplicitPidControlNode, RockerCouplingNode]


def test_the_nodes_match_the_contract(ros):
    watcher = Probe("contract_watcher")
    nodes = [
        RoverKinematicsNode(),
        ExplicitPidControlNode(),
        RockerCouplingNode(),
        GtOdomTfNode(),
        GazeboAdapterNode(),
    ]
    names = [n.get_name() for n in nodes]
    with ros.running(watcher, *nodes):
        # the joint state and odometry subscriptions exist only in explicit_pid mode
        watcher.create_publisher(String, "rover/steer_mode", LATCHED).publish(
            String(data="explicit_pid")
        )
        contract = load_contract(SHARE / "contract.yaml")
        assert contract_problems(watcher, contract, names, timeout=10) == []


@pytest.mark.parametrize("node_class", NODES)
def test_every_key_of_the_parameter_file_is_declared(ros, node_class):
    node = node_class()
    try:
        params = yaml_parameters(SHARE / "config" / "rover_control.yaml", node.get_name())
        assert params
        assert unknown_parameters(node, params) == []
    finally:
        node.destroy_node()
