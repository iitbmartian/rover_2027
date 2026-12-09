"""safety.launch.py starts the estop node: released, and as the contract says."""

from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from rover_node_kit.node.qos import STATE_SUB
from rover_test_utils import (
    NodeProcess,
    Probe,
    contract_problems,
    load_contract,
    wait_for,
)
from std_msgs.msg import Bool

pytestmark = pytest.mark.rostest

SHARE = Path(get_package_share_directory("rover_safety"))


def test_the_launch_starts_the_estop_released_as_the_contract_says(ros):
    launch = NodeProcess(["ros2", "launch", "rover_safety", "safety.launch.py"])
    probe = Probe("safety_launch_probe")
    probe.listen("safety/estop", Bool, STATE_SUB)
    try:
        with ros.running(probe):
            wait_for(lambda: probe.messages("safety/estop"), 20, "the first safety/estop")
            assert probe.messages("safety/estop")[-1].data is False
            contract = load_contract(SHARE / "contract.yaml")
            assert contract_problems(probe, contract, ["estop"], timeout=30) == []
    finally:
        launch.stop()
