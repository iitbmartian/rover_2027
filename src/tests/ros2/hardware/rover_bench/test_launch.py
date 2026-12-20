"""bench.launch.py starts the one node bench, and it matches contract.yaml."""

from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from rover_test_utils import NodeProcess, Probe, contract_problems, load_contract, wait_for

pytestmark = pytest.mark.rostest

SHARE = Path(get_package_share_directory("rover_bench"))
LAUNCH = ["ros2", "launch", "rover_bench", "bench.launch.py"]
BOARDS = ("fr", "fl", "br", "bl", "wrist", "base", "gripper", "shoulder", "elbow")


@pytest.mark.limit(60)
def test_the_bench_starts_and_matches_the_contract(ros):
    launch = NodeProcess([*LAUNCH, "respawn:=false"])
    probe = Probe("bench_launch_probe")
    try:
        with ros.running(probe):
            wait_for(lambda: "bench" in probe.get_node_names(), 30, "the bench")
            contract = load_contract(SHARE / "contract.yaml", on=BOARDS)
            assert contract_problems(probe, contract, ["bench"]) == []
    finally:
        launch.stop()
