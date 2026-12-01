"""The running nodes match contract.yaml, and every key of rover_control.yaml is declared."""

from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from rover_gazebo.gazebo_adapter_node import GazeboAdapterNode
from rover_gazebo.gt_odom_tf import GtOdomTfNode
from rover_gazebo.rocker_coupling_node import RockerCouplingNode
from rover_test_utils import (
    Probe,
    contract_problems,
    load_contract,
    unknown_parameters,
    yaml_parameters,
)

pytestmark = pytest.mark.ros

SHARE = Path(get_package_share_directory("rover_gazebo"))


def test_the_nodes_match_the_contract(ros):
    watcher = Probe("contract_watcher")
    nodes = [RockerCouplingNode(), GtOdomTfNode(), GazeboAdapterNode()]
    names = [n.get_name() for n in nodes]
    with ros.running(watcher, *nodes):
        contract = load_contract(SHARE / "contract.yaml")
        assert contract_problems(watcher, contract, names, timeout=10) == []


def test_every_key_of_the_parameter_file_is_declared(ros):
    node = RockerCouplingNode()
    try:
        params = yaml_parameters(SHARE / "config" / "rover_control.yaml", node.get_name())
        assert params
        assert unknown_parameters(node, params) == []
    finally:
        node.destroy_node()
