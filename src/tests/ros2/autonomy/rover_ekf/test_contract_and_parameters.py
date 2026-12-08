"""The nodes match contract.yaml, and every key of the wheel files is declared."""

from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from rover_ekf.covariance_relay_node import CovarianceRelayNode
from rover_ekf.steer_wheel_relay_node import SteerWheelRelayNode
from rover_ekf.steer_wheel_splitter_node import SteerWheelSplitterNode
from rover_ekf.wheel_body_velocity_node import WheelBodyVelocityNode
from rover_test_utils import (
    Probe,
    contract_problems,
    load_contract,
    unknown_parameters,
    yaml_parameters,
)

pytestmark = pytest.mark.ros

SHARE = Path(get_package_share_directory("rover_ekf"))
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


@pytest.mark.parametrize("noisy,stddev", [(False, 0.0), (True, 3.3367)])
@pytest.mark.parametrize("wheel", WHEELS)
def test_every_key_of_the_wheel_files_is_declared(ros, wheel, noisy, stddev):
    node = SteerWheelRelayNode()
    try:
        params = yaml_parameters(SHARE / "config" / "steer_wheels.yaml", wheel)
        if noisy:
            params |= yaml_parameters(SHARE / "config" / "steer_wheels_noisy.yaml", wheel)
        assert params == {
            "wheel": wheel,
            "noise_mean": 0.0,
            "noise_stddev": stddev,
            "steer_noise_stddev": 0.0,
        }
        assert unknown_parameters(node, params) == []
        assert node.get_parameter("wheel_radius").value == 0.14985
    finally:
        node.destroy_node()
