"""The running Gazebo adapter matches its entries (by: gazebo) of contract.yaml."""

from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from rover_actuation.gazebo_adapter_node import GazeboAdapterNode
from rover_test_utils import Probe, contract_problems, load_contract

pytestmark = pytest.mark.ros

SHARE = Path(get_package_share_directory("rover_actuation"))


def test_the_adapter_matches_the_contract(ros):
    watcher, node = Probe("contract_watcher"), GazeboAdapterNode()
    with ros.running(watcher, node):
        contract = load_contract(SHARE / "contract.yaml", by="all")
        own = {
            s: [e for e in contract[s] if e.get("by") == "gazebo"]
            for s in contract
            if s in ("subscribes", "publishes")
        }
        assert contract_problems(watcher, own, [node.get_name()], timeout=10) == []
