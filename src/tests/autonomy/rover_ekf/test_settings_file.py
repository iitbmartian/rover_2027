"""wheel_odometry.yaml repeats the defaults in the code, and every key is declared."""

from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from rover_ekf.covariance_relay_node import CovarianceRelayNode
from rover_ekf.steer_wheel_relay_node import SteerWheelRelayNode
from rover_ekf.steer_wheel_splitter_node import SteerWheelSplitterNode
from rover_ekf.wheel_body_velocity_node import WheelBodyVelocityNode
from rover_test_utils import unknown_parameters, yaml_parameters

pytestmark = pytest.mark.ros

FILE = Path(get_package_share_directory("rover_ekf")) / "config" / "wheel_odometry.yaml"
NODES = [
    (CovarianceRelayNode, "covariance_relay"),
    (SteerWheelSplitterNode, "steer_wheel_splitter"),
    (WheelBodyVelocityNode, "wheel_body_velocity"),
    (SteerWheelRelayNode, "wheel_fl"),
    (SteerWheelRelayNode, "wheel_fr"),
    (SteerWheelRelayNode, "wheel_rl"),
    (SteerWheelRelayNode, "wheel_rr"),
]


@pytest.mark.parametrize("kind,name", NODES, ids=[n for _, n in NODES])
def test_the_file_repeats_the_defaults(ros, kind, name):
    node = kind()
    try:
        params = yaml_parameters(FILE, name)
        assert params
        assert unknown_parameters(node, params) == []
        for key, value in params.items():
            got = node.get_parameter(key).value
            assert (list(got) if isinstance(value, list) else got) == value, key
    finally:
        node.destroy_node()
