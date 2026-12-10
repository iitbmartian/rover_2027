"""mobility_nodes.launch.py starts the nodes asked for, each with its files in the order of
NodeSettings, and its placeholders renamed."""

import importlib.util
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction

pytestmark = pytest.mark.unit

PATH = (
    Path(get_package_share_directory("rover_drive_control")) / "launch" / "mobility_nodes.launch.py"
)


def started(monkeypatch, **given):
    spec = importlib.util.spec_from_file_location("mobility_nodes", PATH)
    launch = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(launch)
    seen = {}
    monkeypatch.setattr(launch, "Node", lambda **kw: seen.setdefault(kw["name"], kw))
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


def test_by_default_it_starts_the_three_control_nodes(monkeypatch):
    assert sorted(started(monkeypatch)) == [
        "swerve_kinematics",
        "wheel_controller",
        "wheel_odometry",
    ]


def test_nodes_and_model_pick_what_starts(monkeypatch):
    seen = started(monkeypatch, nodes="swerve_kinematics", model="true")
    assert sorted(seen) == ["model_joints", "swerve_kinematics"]


def test_a_node_that_is_not_a_drive_node_is_refused(monkeypatch):
    with pytest.raises(RuntimeError, match="twist_mux"):
        started(monkeypatch, nodes="twist_mux")


def test_limits_estop_timeout_and_its_file_come_first_then_given_files_and_the_clock(
    monkeypatch,
):
    seen = started(monkeypatch, params="/a/target.yaml", late_params="/a/late.yaml")
    parameters = seen["wheel_controller"]["parameters"]
    assert [Path(p).name for p in parameters[:5]] == [
        "limits.yaml",
        "estop_timeout.yaml",
        "loops.yaml",
        "dynamic.yaml",  # the controller's extra file, read in both modes
        "target.yaml",
    ]
    assert parameters[5:] == [{"use_sim_time": False}, "/a/late.yaml"]
    assert Path(parameters[2]).parent.as_posix().endswith("mobility/nodes")


def test_health_adds_the_health_node_with_its_own_file_and_names(monkeypatch):
    seen = started(monkeypatch, health="true")
    assert sorted(seen) == [
        "mobility_health",
        "swerve_kinematics",
        "wheel_controller",
        "wheel_odometry",
    ]
    health = seen["mobility_health"]
    assert [Path(p).name for p in health["parameters"][:2]] == ["limits.yaml", "health.yaml"]
    assert ("health_report", "mobility/health") in health["remappings"]
    assert health["executable"] == "mobility_health"


def test_the_health_node_is_off_unless_asked_for(monkeypatch):
    assert "mobility_health" not in started(monkeypatch)
    assert "mobility_health" not in started(monkeypatch, health="false")


def test_the_health_node_can_watch_a_stack_that_runs_elsewhere(monkeypatch):
    assert sorted(started(monkeypatch, nodes="mobility_health")) == ["mobility_health"]
