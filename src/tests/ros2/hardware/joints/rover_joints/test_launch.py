"""joints.launch.py starts wheel_joints and arm_joints.launch.py arm_joints, and each matches
contract.yaml."""

from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from rover_test_utils import NodeProcess, Probe, contract_problems, load_contract, wait_for

pytestmark = pytest.mark.rostest

SHARE = Path(get_package_share_directory("rover_joints"))


@pytest.mark.limit(60)
@pytest.mark.parametrize(
    "file, node", (("joints.launch.py", "wheel_joints"), ("arm_joints.launch.py", "arm_joints"))
)
def test_the_joints_start_and_match_the_contract(ros, file, node):
    launch = NodeProcess(["ros2", "launch", "rover_joints", file])
    probe = Probe("joints_launch_probe")
    try:
        with ros.running(probe):
            wait_for(lambda: node in probe.get_node_names(), 30, node)
            contract = load_contract(SHARE / "contract.yaml", by=node)
            assert contract_problems(probe, contract, [node], timeout=10) == []
    finally:
        launch.stop()
