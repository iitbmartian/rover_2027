"""localization_base.yaml gives the nodes only names they declare, with their default values."""

from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from rover_localization_base.covariance_relay_node import CovarianceRelayNode
from rover_localization_base.gps_relay_node import GpsRelayNode
from rover_localization_base.steer_wheel_relay_node import SteerWheelRelayNode
from rover_localization_base.steer_wheel_splitter_node import SteerWheelSplitterNode
from rover_localization_base.wheel_body_velocity_node import WheelBodyVelocityNode
from rover_localization_base.wheel_settings import (
    gps_relay_parameters,
    load_wheel_settings,
    node_parameters,
    wheel_switches,
)
from rover_test_utils import unknown_parameters

pytestmark = pytest.mark.ros

LAUNCH = Path(get_package_share_directory("rover_localization_base")) / "launch"
FILE = LAUNCH.parent / "config" / "localization_base.yaml"
NODES = [
    (CovarianceRelayNode, "covariance_relay"),
    (SteerWheelSplitterNode, "steer_wheel_splitter"),
    (WheelBodyVelocityNode, "wheel_body_velocity"),
    (SteerWheelRelayNode, "wheel_fl"),
    (SteerWheelRelayNode, "wheel_fr"),
    (SteerWheelRelayNode, "wheel_rl"),
    (SteerWheelRelayNode, "wheel_rr"),
]


@pytest.mark.parametrize("noisy", [False, True])
@pytest.mark.parametrize("kind,name", NODES, ids=[n for _, n in NODES])
def test_the_file_repeats_the_defaults(ros, kind, name, noisy):
    settings = load_wheel_settings(FILE)
    params = node_parameters(settings, wheel_switches(settings, {"noisy_wheels": str(noisy)}))[name]
    node = kind()
    try:
        assert params
        assert unknown_parameters(node, {k: v for k, v in params.items() if k != "wheel"}) == []
        for key, value in params.items():
            if key in ("angular_velocity_variance", "linear_acceleration_variance"):
                continue  # computed from the noise in the file
            if key in ("use_sim_time", "noise_mean", "noise_stddev", "steer_noise_stddev") or (
                key == "wheel"
            ):
                continue  # not in the node's defaults: the clock, test noise, the wheel of a relay
            got = node.get_parameter(key).value
            assert (list(got) if isinstance(value, list) else got) == value, key
    finally:
        node.destroy_node()


def test_the_file_gives_the_wheel_relays_their_wheel_and_test_noise(ros):
    settings = load_wheel_settings(FILE)
    quiet = node_parameters(settings, wheel_switches(settings))
    noisy = node_parameters(settings, wheel_switches(settings, {"noisy_wheels": "true"}))
    for wheel in ("wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr"):
        assert quiet[wheel]["wheel"] == wheel
        assert "noise_stddev" not in quiet[wheel]
        assert noisy[wheel]["noise_stddev"] == 3.3367
    node = SteerWheelRelayNode()
    try:
        assert node.get_parameter("wheel_radius").value == 0.14985
    finally:
        node.destroy_node()


def test_the_file_repeats_the_defaults_of_the_gps_relay(ros):
    params = gps_relay_parameters(load_wheel_settings(FILE))
    node = GpsRelayNode()
    try:
        assert unknown_parameters(node, params) == []
        assert node.get_parameter("origin_fixes").value == params["origin_fixes"]
    finally:
        node.destroy_node()


@pytest.mark.parametrize("name", ["wheel_odometry.launch.py", "gps_fusion.launch.py"])
def test_the_launch_files_take_every_value_from_the_file_unless_told_otherwise(name):
    # an empty argument means the file's value, so that a value is only ever written in one place
    import importlib.util

    from launch.actions import DeclareLaunchArgument

    spec = importlib.util.spec_from_file_location("launch_file", LAUNCH / name)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    defaults = {
        e.name: e.default_value
        for e in module.generate_launch_description().entities
        if isinstance(e, DeclareLaunchArgument)
    }
    assert "use_sim_time" in defaults
    assert all(
        "".join(getattr(part, "text", "") for part in value) == "" for value in defaults.values()
    )
    # and the real clock is what the file says, the real rover has no /clock
    assert load_wheel_settings(FILE)["switches"]["use_sim_time"] is False
