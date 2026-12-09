"""safety.launch.py starts the estop node with its settings after the shared limits."""

import importlib.util
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction

pytestmark = pytest.mark.unit

PATH = Path(get_package_share_directory("rover_safety")) / "launch" / "safety.launch.py"


def started(monkeypatch, **given):
    spec = importlib.util.spec_from_file_location("safety_launch", PATH)
    launch = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(launch)
    seen = []
    monkeypatch.setattr(launch, "Node", lambda **kw: seen.append(kw) or kw)
    context = LaunchContext()
    for entity in launch.generate_launch_description().entities:
        if isinstance(entity, DeclareLaunchArgument):
            entity.execute(context)
    context.launch_configurations.update(given)
    for entity in launch.generate_launch_description().entities:
        if isinstance(entity, OpaqueFunction):
            entity.execute(context)
    return seen


def test_it_starts_the_estop_node_again_when_it_dies(monkeypatch):
    (node,) = started(monkeypatch)
    assert (node["package"], node["executable"], node["name"]) == ("rover_safety", "estop", "estop")
    assert node["respawn"] is True


def test_the_limits_come_first_then_its_file_then_wall_time(monkeypatch):
    (node,) = started(monkeypatch)
    names = [Path(p).name for p in node["parameters"][:-1]]
    assert names == ["rover_limits.yaml", "estop.yaml"]
    assert node["parameters"][-1] == {"use_sim_time": False}


def test_params_load_after_its_file(monkeypatch):
    (node,) = started(monkeypatch, params="/a/one.yaml, /a/two.yaml")
    names = [Path(p).name for p in node["parameters"][:-1]]
    assert names[-2:] == ["one.yaml", "two.yaml"]
