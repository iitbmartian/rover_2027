"""Every key in config/rover_control.yaml must be a parameter its node declares.

ROS ignores a key a node never declared, so a misspelt name leaves the default in place without
any message. These tests catch it.
"""

from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from rover_gazebo.control_node import ExplicitPidControlNode
from rover_gazebo.rocker_coupling_node import RockerCouplingNode
from rover_gazebo.rocker_hold_node import RockerHoldNode
from rover_gazebo.rover_kinematics_node import RoverKinematicsNode
from rover_test_utils import unknown_parameters, yaml_parameters

CONFIG = Path(get_package_share_directory("rover_gazebo")) / "config" / "rover_control.yaml"

pytestmark = pytest.mark.ros


@pytest.mark.parametrize(
    "node_class",
    [RoverKinematicsNode, ExplicitPidControlNode, RockerCouplingNode, RockerHoldNode],
)
def test_every_yaml_key_is_declared_by_its_node(ros, node_class):
    node = node_class()
    try:
        params = yaml_parameters(CONFIG, node.get_name())
        assert params, f"{CONFIG.name} has no block for {node.get_name()}"
        assert unknown_parameters(node, params) == []
    finally:
        node.destroy_node()
