"""The nodes match contract.yaml."""

from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from rover_localization_base.covariance_relay_node import CovarianceRelayNode
from rover_localization_base.gps_relay_node import GpsRelayNode
from rover_localization_base.steer_wheel_relay_node import SteerWheelRelayNode
from rover_localization_base.steer_wheel_splitter_node import SteerWheelSplitterNode
from rover_localization_base.wheel_body_velocity_node import WheelBodyVelocityNode
from rover_test_utils import Probe, contract_problems, load_contract

pytestmark = pytest.mark.ros

SHARE = Path(get_package_share_directory("rover_localization_base"))
WHEELS = ("wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr")


def test_the_nodes_match_the_contract(ros):
    """The topics of the robot_localization nodes are checked by the launch test."""
    watcher = Probe("contract_watcher")
    # one relay can run under this name here, so its wheel is the default, wheel_fl
    nodes = [
        SteerWheelSplitterNode(),
        SteerWheelRelayNode(),
        WheelBodyVelocityNode(),
        CovarianceRelayNode(),
        GpsRelayNode(),
    ]
    contract = load_contract(SHARE / "contract.yaml")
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
    with ros.running(watcher, *nodes):
        names = [n.get_name() for n in nodes]
        assert contract_problems(watcher, contract, names, timeout=10) == []
