"""joints.launch.py starts the one node wheel_joints, and it matches contract.yaml."""

from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from rover_test_utils import NodeProcess, Probe, contract_problems, load_contract, wait_for

pytestmark = pytest.mark.rostest

SHARE = Path(get_package_share_directory("rover_joints"))


@pytest.mark.limit(60)
def test_the_joints_start_and_match_the_contract(ros):
    launch = NodeProcess(["ros2", "launch", "rover_joints", "joints.launch.py"])
    probe = Probe("joints_launch_probe")
    try:
        with ros.running(probe):
            wait_for(lambda: "wheel_joints" in probe.get_node_names(), 30, "wheel_joints")
            contract = load_contract(SHARE / "contract.yaml", by="wheel_joints")
            assert contract_problems(probe, contract, ["wheel_joints"], timeout=10) == []
    finally:
        launch.stop()
