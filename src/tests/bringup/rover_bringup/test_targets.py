"""Mock, simulator and real rover start the same core nodes with the same shared files."""

import importlib.util
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext

pytestmark = pytest.mark.unit

PATH = Path(get_package_share_directory("rover_bringup")) / "launch" / "mobility.launch.py"
spec = importlib.util.spec_from_file_location("mobility_launch", PATH)
mobility = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mobility)

CORE = ["swerve_kinematics", "wheel_controller", "wheel_odometry"]


def started(monkeypatch, domain, **arguments):
    """{node name: the keyword arguments its Node action was given}."""
    seen = {}
    monkeypatch.setattr(mobility, "Node", lambda **kw: seen.setdefault(kw["name"], kw))
    context = LaunchContext()
    for name, default, _, _ in mobility.ARGUMENTS:
        context.launch_configurations[name] = default
    context.launch_configurations.update(domain=domain, publish_odom="true", **arguments)
    mobility.setup(context)
    return seen


def files(node):
    return [Path(p).name for p in node["parameters"] if isinstance(p, str)]


@pytest.mark.parametrize("domain", list(mobility.DOMAINS))
def test_every_target_runs_the_same_core_with_the_shared_files(monkeypatch, domain):
    nodes = started(monkeypatch, domain)
    _, _, adapter, settings, _ = mobility.DOMAINS[domain]
    assert sorted(nodes) == sorted([adapter, *CORE])
    for name in CORE:
        assert files(nodes[name]) == ["rover_limits.yaml", "mobility.yaml", settings]
        assert nodes[name]["package"] == "rover_mobility"


@pytest.mark.parametrize("name,value", [("max_speed", 2.0), ("min_turn_radius", 0.5)])
def test_a_file_that_loosens_a_limit_is_refused(monkeypatch, tmp_path, name, value):
    extra = tmp_path / "extra.yaml"
    extra.write_text(f"/**:\n  ros__parameters:\n    {name}: {value}\n")
    with pytest.raises(RuntimeError, match=name):
        started(monkeypatch, "mock", extra_params=str(extra))


def test_a_file_may_lower_a_limit(monkeypatch, tmp_path):
    extra = tmp_path / "slow.yaml"
    extra.write_text("swerve_kinematics:\n  ros__parameters:\n    max_speed: 0.3\n")
    nodes = started(monkeypatch, "mock", extra_params=str(extra))
    assert files(nodes["swerve_kinematics"])[-1] == "slow.yaml"
