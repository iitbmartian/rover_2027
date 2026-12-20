"""joints.launch.py starts wheel_joints with the wheel files of configs/joints."""

import importlib.util
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction

pytestmark = pytest.mark.unit

PATH = Path(get_package_share_directory("rover_joints")) / "launch" / "joints.launch.py"


def started(monkeypatch, **given):
    """The arguments of the Node actions the launch file makes."""
    spec = importlib.util.spec_from_file_location("joints_launch", PATH)
    launch = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(launch)
    seen = []
    monkeypatch.setattr(launch, "Node", lambda **kw: seen.append(kw) or kw)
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


def test_it_starts_wheel_joints_with_the_files_of_the_joints_folder(monkeypatch, tmp_path):
    extra = tmp_path / "extra.yaml"
    extra.write_text("wheel_joints:\n  ros__parameters: {max_duty: 0.5}\n", encoding="utf-8")
    (node,) = started(monkeypatch, params=str(extra))
    assert (node["package"], node["executable"]) == ("rover_joints", "wheel_joints")
    paths = [Path(p) for p in node["parameters"][:-1]]
    assert [p.name for p in paths] == ["wheels.yaml", "sensors.yaml", "filter.yaml", "extra.yaml"]
    assert paths[0].parent.as_posix().endswith("joints/mobility")
    assert node["parameters"][-1] == {"use_sim_time": False}


def test_a_crashed_node_stays_down(monkeypatch):
    # a node that comes back by itself would go on with an effort that is still held
    (node,) = started(monkeypatch)
    assert not node.get("respawn")


def test_a_renamed_topic_reaches_the_node(monkeypatch, tmp_path):
    names = tmp_path / "names.yaml"
    names.write_text("names: {mobility/effort_cmd: rover/effort}\n", encoding="utf-8")
    (node,) = started(monkeypatch, names=str(names))
    assert ("mobility/effort_cmd", "rover/effort") in node["remappings"]


def test_a_file_with_a_block_of_an_old_node_is_refused(monkeypatch, tmp_path):
    old = tmp_path / "old.yaml"
    old.write_text("can_adapter:\n  ros__parameters: {max_duty: 1.0}\n", encoding="utf-8")
    with pytest.raises(RuntimeError, match="wheel_joints"):
        started(monkeypatch, params=str(old))
