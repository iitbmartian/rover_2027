"""biobox.launch.py starts biobox_driver as the contract says."""

from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from rover_test_utils import NodeProcess, Probe, contract_problems, load_contract

pytestmark = pytest.mark.rostest

SHARE = Path(get_package_share_directory("rover_biobox"))
NODES = ["biobox_driver"]


def test_the_launch_starts_every_node_as_the_contract_says(ros):
    launch = NodeProcess(["ros2", "launch", "rover_biobox", "biobox.launch.py"])
    probe = Probe("biobox_launch_probe")
    try:
        with ros.running(probe):
            contract = load_contract(SHARE / "contract.yaml")
            assert contract_problems(probe, contract, NODES, timeout=30) == []
    finally:
        launch.stop()
