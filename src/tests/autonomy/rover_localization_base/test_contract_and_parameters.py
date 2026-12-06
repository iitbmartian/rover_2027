"""The nodes match contract.yaml."""

from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from rover_test_utils import NodeProcess, Probe, contract_problems, load_contract, program, wait_for

pytestmark = pytest.mark.ros

SHARE = Path(get_package_share_directory("rover_localization_base"))
WHEELS = ("wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr")
NODES = (
    "steer_wheel_splitter",
    "steer_wheel_relay",
    "wheel_body_velocity",
    "covariance_relay",
    "gps_relay",
)


def test_the_nodes_match_the_contract(ros):
    """The topics of the robot_localization nodes are checked by the launch test."""
    watcher = Probe("contract_watcher")
    contract = load_contract(SHARE / "contract.yaml")
    # one relay can run under this name here, so its wheel is the default, wheel_fl
    others = tuple(f"{w}/{t}" for w in WHEELS[1:] for t in ("noise_mode", "odom_relayed"))
    for side in ("publishes", "subscribes"):
        contract[side] = [
            entry
            for entry in contract[side]
            if "from" not in entry and (entry["topic"] not in others)
        ]
    # the body velocity node still subscribes the other wheels, which no relay here publishes
    contract["subscribes"] += [
        {"topic": f"{w}/odom_relayed", "type": "nav_msgs/msg/Odometry"} for w in WHEELS[1:]
    ]
    processes = [NodeProcess(program("rover_localization_base", n)) for n in NODES]
    try:
        with ros.running(watcher):
            wait_for(lambda: set(NODES) <= set(watcher.get_node_names()), 60, "the nodes")
            assert contract_problems(watcher, contract, list(NODES), timeout=15) == []
    finally:
        for p in processes:
            p.__exit__(None, None, None)
