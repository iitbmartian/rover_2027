# The nodes against contract.yaml. No node yet: each one that comes is added to NODES.
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from rover_test_utils import Probe, contract_problems, load_contract

CONTRACT = load_contract(Path(get_package_share_directory("rover_sensors")) / "contract.yaml")
NODES = []
pytestmark = pytest.mark.ros


def test_the_nodes_match_the_contract(ros):
    watcher = Probe("contract_watcher")
    with ros.running(watcher):
        assert contract_problems(watcher, CONTRACT, NODES, timeout=5) == []
