"""adapter.launch.py starts gazebo_adapter with the limits, its own file, the files it is given and
the clock it is told."""

import importlib.util
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction

pytestmark = pytest.mark.unit

PATH = Path(get_package_share_directory("rover_gazebo")) / "launch" / "adapter.launch.py"


def started(monkeypatch, **given):
    import rover_node_kit.launch.adapter_launch as adapter_launch

    seen = []
    monkeypatch.setattr(adapter_launch, "Node", lambda **kw: seen.append(kw) or kw)
    spec = importlib.util.spec_from_file_location("gazebo_adapter_launch", PATH)
    launch = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(launch)
    entities = launch.generate_launch_description().entities
    context = LaunchContext()
    for entity in entities:
        if isinstance(entity, DeclareLaunchArgument):
            entity.execute(context)
    context.launch_configurations.update(given)
    for entity in entities:
        if isinstance(entity, OpaqueFunction):
            entity.execute(context)
    return seen


def test_it_starts_the_adapter_with_its_own_file_after_the_limits(monkeypatch):
    (node,) = started(monkeypatch)
    assert (node["package"], node["executable"], node["name"]) == (
        "rover_gazebo",
        "gazebo_adapter.py",
        "gazebo_adapter",
    )
    assert [Path(p).name for p in node["parameters"][:-1]] == [
        "rover_limits.yaml",
        "gazebo_drive.yaml",
    ]
    assert node["parameters"][-1] == {"use_sim_time": False}


def test_the_given_files_and_the_clock_follow(monkeypatch):
    (node,) = started(
        monkeypatch, params="/a/extra.yaml", late_params="/a/late.yaml", use_sim_time="true"
    )
    assert node["parameters"][2:] == ["/a/extra.yaml", {"use_sim_time": True}, "/a/late.yaml"]
