"""wheel_odometry.yaml repeats the defaults in the code, and every key is declared."""

import importlib.util
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch.utilities import perform_substitutions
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


@pytest.mark.parametrize("name", ["ekf.launch.py", "gps_fusion.launch.py"])
def test_the_real_clock_is_the_default(name):
    # the real rover has no /clock, simulator users pass use_sim_time:=true
    spec = importlib.util.spec_from_file_location("launch_file", FILE.parents[1] / "launch" / name)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    (default,) = [
        e.default_value
        for e in module.generate_launch_description().entities
        if isinstance(e, DeclareLaunchArgument) and e.name == "use_sim_time"
    ]
    assert perform_substitutions(LaunchContext(), default) == "false"


def test_the_high_rate_file_passes_every_wheel_sample(ros):
    node = SteerWheelSplitterNode()
    try:
        params = yaml_parameters(FILE.with_name("high_rate.yaml"), "steer_wheel_splitter")
        assert unknown_parameters(node, params) == []
        assert params == {"min_dt": 0.0}
    finally:
        node.destroy_node()
