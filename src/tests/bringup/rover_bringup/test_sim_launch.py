"""The simulator launch starts the drive stack, and the two launch files do not include each other
for ever. Read from the launch descriptions, nothing is started."""

import importlib.util
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, LogInfo

pytestmark = pytest.mark.unit

LAUNCH = Path(get_package_share_directory("rover_bringup")) / "launch"


def load(name):
    spec = importlib.util.spec_from_file_location(name, LAUNCH / f"{name}.launch.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def recorded_includes(monkeypatch, module):
    seen = []

    def record(source, launch_arguments=()):
        seen.append(dict(launch_arguments))
        return LogInfo(msg="include")

    monkeypatch.setattr(module, "IncludeLaunchDescription", record)
    return seen


def test_the_simulator_starts_the_gazebo_stack_and_no_second_simulator(monkeypatch):
    sim = load("sim")
    seen = recorded_includes(monkeypatch, sim)
    entities = sim.generate_launch_description().entities
    declared = {a.name: a for a in entities if isinstance(a, DeclareLaunchArgument)}
    assert "drive_stack" in declared
    stack = [a for a in seen if a.get("domain") == "gazebo"]
    assert len(stack) == 1
    assert (stack[0]["include_sim"], stack[0]["input"], stack[0]["use_sim_time"]) == (
        "false",
        "none",
        "true",
    )


def test_the_stack_includes_a_simulator_without_a_second_stack_or_teleop(monkeypatch):
    mobility = load("mobility")
    seen = recorded_includes(monkeypatch, mobility)
    context = LaunchContext()
    for name, default, _choices, _text in mobility.ARGUMENTS:
        context.launch_configurations[name] = default
    context.launch_configurations.update(domain="gazebo", include_sim="true", input="keyboard")
    mobility.setup(context)
    assert len(seen) == 1
    assert (seen[0]["drive_stack"], seen[0]["teleop"], seen[0]["teleop_gui"]) == (
        "false",
        "false",
        "false",
    )
