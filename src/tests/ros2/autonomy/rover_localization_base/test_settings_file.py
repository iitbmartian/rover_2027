"""localization_base.yaml gives the nodes only names they declare, with the type they declare."""

from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from rover_localization_base.wheel_settings import (
    gps_relay_parameters,
    load_wheel_settings,
    node_parameters,
    wheel_switches,
)
from rover_test_utils import NodeProcess, Probe, declared_parameters, program

pytestmark = pytest.mark.ros

LAUNCH = Path(get_package_share_directory("rover_localization_base")) / "launch"
FILE = LAUNCH.parent / "config" / "localization_base.yaml"
NODES = [
    ("covariance_relay", "covariance_relay"),
    ("steer_wheel_splitter", "steer_wheel_splitter"),
    ("wheel_body_velocity", "wheel_body_velocity"),
    ("steer_wheel_relay", "wheel_fl"),
    ("steer_wheel_relay", "wheel_fr"),
    ("steer_wheel_relay", "wheel_rl"),
    ("steer_wheel_relay", "wheel_rr"),
]


def parameters_file(tmp_path, node, params):
    path = tmp_path / f"{node}.yaml"
    path.write_text(yaml.safe_dump({node: {"ros__parameters": params}}))
    return str(path)


def declared_by(ros, tmp_path, executable, node, params):
    """The parameters of a node started with a params file, once it runs: the types are checked
    by the node, which stops at a parameter of the wrong type."""
    probe = Probe("declared_probe")
    argv = program("rover_localization_base", executable, remaps=(f"__node:={node}",))
    argv += ["--params-file", parameters_file(tmp_path, node, params)]
    with ros.running(probe), NodeProcess(argv) as process:
        try:
            return declared_parameters(probe, node, timeout=30)
        except AssertionError:
            raise AssertionError(process.output()) from None


@pytest.mark.parametrize("noisy", [False, True])
@pytest.mark.parametrize("executable,node", NODES, ids=[n for _, n in NODES])
def test_the_file_names_only_declared_parameters(ros, tmp_path, executable, node, noisy):
    settings = load_wheel_settings(FILE)
    params = node_parameters(settings, wheel_switches(settings, {"noisy_wheels": str(noisy)}))[node]
    declared = declared_by(ros, tmp_path, executable, node, params)
    assert params
    assert sorted(set(params) - declared) == []  # a misspelt key leaves a default in place


def test_the_file_gives_the_wheel_relays_their_wheel_and_test_noise():
    settings = load_wheel_settings(FILE)
    quiet = node_parameters(settings, wheel_switches(settings))
    noisy = node_parameters(settings, wheel_switches(settings, {"noisy_wheels": "true"}))
    for wheel in ("wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr"):
        assert quiet[wheel]["wheel"] == wheel
        assert "noise_stddev" not in quiet[wheel]
        assert noisy[wheel]["noise_stddev"] == 3.3367


def test_the_file_names_only_declared_parameters_of_the_gps_relay(ros, tmp_path):
    params = gps_relay_parameters(load_wheel_settings(FILE))
    declared = declared_by(ros, tmp_path, "gps_relay", "gps_relay", params)
    assert sorted(set(params) - declared) == []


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
