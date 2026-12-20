"""sim.launch.py starts one simulator and the rover's joints in it. Read from the launch
description, nothing is started."""

import importlib.util
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from rover_gazebo.launching.gazebo_model import GazeboModel

pytestmark = pytest.mark.unit

PATH = Path(get_package_share_directory("rover_bringup")) / "launch" / "sim.launch.py"
spec = importlib.util.spec_from_file_location("sim_launch", PATH)
sim = importlib.util.module_from_spec(spec)
spec.loader.exec_module(sim)


def started(monkeypatch, **given):
    """{launch file: arguments} of the includes that sim.launch.py starts with these arguments."""
    seen = {}

    class Recorded(sim.Include):
        def action(self):
            seen[self.launch_file] = dict(self.arguments)
            return super().action()

    monkeypatch.setattr(sim, "Include", Recorded)
    entities = sim.generate_launch_description().entities
    context = LaunchContext()
    for entity in entities:
        if isinstance(entity, DeclareLaunchArgument):
            entity.execute(context)
    context.launch_configurations.update(given)
    for entity in entities:
        if isinstance(entity, OpaqueFunction):
            entity.execute(context)
    return seen


def test_gazebo_is_the_default_and_starts_its_launch_file_then_the_joints(monkeypatch):
    seen = started(monkeypatch)
    assert list(seen) == ["gazebo.launch.py", "joints.launch.py"]
    assert seen["gazebo.launch.py"] == {
        "world": "empty_world.sdf",
        "physics_engine": "",
        "gui": "true",
        "x": "0.0",
        "y": "0.0",
        "z": "0.02",
        "yaw": "0.0",
    }


def test_the_joints_of_gazebo_get_the_model_and_the_simulators_joint_states(monkeypatch):
    seen = started(monkeypatch, gz_version="fortress", mass_scale="2.0", mesh_collision="true")
    joints = seen["joints.launch.py"]
    assert joints["domain"] == "gazebo"
    assert joints["model_joint_states"] == "gz/joint_states"
    assert joints["model_arguments"] == GazeboModel.read().arguments("fortress", "2.0", "true")
    assert joints["model_arguments"].startswith(
        "sim:=fortress mass_scale:=2.0 mesh_collision:=true"
    )


def test_every_argument_that_could_leak_into_the_joints_is_given(monkeypatch):
    seen = started(monkeypatch, names="renamed.yaml")
    joints = seen["joints.launch.py"]
    assert (joints["params"], joints["names"], joints["use_sim_time"]) == (
        "",
        "renamed.yaml",
        "auto",
    )
    assert {"unity_control", "lockstep", "link"} <= set(joints)


def test_unity_starts_the_endpoint_and_the_joints_with_its_control_arguments(monkeypatch):
    seen = started(
        monkeypatch, sim="unity", unity_control="effort", lockstep="true", link="rover", port="1"
    )
    assert list(seen) == ["endpoint.launch.py", "joints.launch.py"]
    assert seen["endpoint.launch.py"] == {"ros_ip": "127.0.0.1", "port": "1"}
    joints = seen["joints.launch.py"]
    assert joints["domain"] == "unity"
    assert (joints["unity_control"], joints["lockstep"], joints["link"]) == (
        "effort",
        "true",
        "rover",
    )
    assert (joints["model_arguments"], joints["model_joint_states"]) == ("", "")


def test_the_drive_stack_and_the_brake_are_not_started_here():
    names = {a.name for a in sim.generate_launch_description().entities
             if isinstance(a, DeclareLaunchArgument)}  # fmt: skip
    assert not names & {"drive_stack", "teleop", "teleop_gui", "publish_odom"}
    assert {"sim", "gz_version", "unity_control", "lockstep", "link"} <= names


def test_no_argument_leaks_into_an_included_launch_file():
    """gz_version is a name here and a number in ros_gz_sim: leaked, Gazebo does not start."""
    context = LaunchContext()
    context.launch_configurations["gz_version"] = "harmonic"
    group = sim.Include("rover_gazebo", "gazebo.launch.py", {"world": "w"}).action()
    for action in group.execute(context):
        if isinstance(action, IncludeLaunchDescription):
            break
        action.execute(context)
    assert isinstance(action, IncludeLaunchDescription)
    assert "gz_version" not in context.launch_configurations
