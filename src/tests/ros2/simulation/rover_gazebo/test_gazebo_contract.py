"""The running Gazebo adapter matches its entries (by: gazebo) of contract.yaml."""

from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from rover_gazebo.drive.gazebo_drive_node import GazeboDriveNode
from rover_test_utils import Probe, contract_problems, file_overrides, load_contract

pytestmark = pytest.mark.ros

SHARE = Path(get_package_share_directory("rover_gazebo"))


def test_the_adapter_matches_the_contract(ros):
    settings = file_overrides("gazebo_adapter", SHARE / "config" / "drive" / "adapter.yaml")
    watcher, node = Probe("contract_watcher"), GazeboDriveNode(parameter_overrides=settings)
    with ros.running(watcher, node):
        contract = load_contract(SHARE / "contract.yaml", by="all")
        own = {
            s: [e for e in contract[s] if e.get("by") == "gazebo"]
            for s in contract
            if s in ("subscribes", "publishes")
        }
        assert contract_problems(watcher, own, [node.get_name()], timeout=10) == []
