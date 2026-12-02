"""The running nodes match contract.yaml."""

from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from rover_gazebo.gazebo_adapter_node import GazeboAdapterNode
from rover_gazebo.gt_odom_tf import GtOdomTfNode
from rover_test_utils import Probe, contract_problems, load_contract

pytestmark = pytest.mark.ros

SHARE = Path(get_package_share_directory("rover_gazebo"))


def test_the_nodes_match_the_contract(ros):
    watcher = Probe("contract_watcher")
    nodes = [GtOdomTfNode(), GazeboAdapterNode()]
    names = [n.get_name() for n in nodes]
    with ros.running(watcher, *nodes):
        contract = load_contract(SHARE / "contract.yaml")
        assert contract_problems(watcher, contract, names, timeout=10) == []
