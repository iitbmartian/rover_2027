"""The simulator launch starts the drive stack, and the two launch files do not include each other
for ever. Read from the launch descriptions, nothing is started."""

import importlib.util
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, GroupAction, LogInfo, OpaqueFunction
from rover_motor_model.motor_model import MotorModel
from rover_motor_model.motor_settings import DRIVE_MOTOR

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


def test_the_terminal_and_the_window_teleop_are_not_started_together(monkeypatch):
    sim = load("sim")
    recorded_includes(monkeypatch, sim)
    context = LaunchContext()
    entities = sim.generate_launch_description().entities
    for action in entities:
        if isinstance(action, DeclareLaunchArgument):
            context.launch_configurations[action.name] = "".join(
                part.text for part in action.default_value or []
            )
    start = next(a for a in entities if isinstance(a, OpaqueFunction))
    context.launch_configurations.update(teleop="true", teleop_gui="true")
    with pytest.raises(RuntimeError, match="teleop:=true and teleop_gui:=true"):
        start.execute(context)
    context.launch_configurations.update(teleop="true", teleop_gui="auto")
    assert start.execute(context)  # the terminal teleop alone is fine
    context.launch_configurations.update(teleop="false", teleop_gui="auto")
    assert start.execute(context)  # and so is the window, which is what auto means


def test_the_stack_includes_a_simulator_without_a_second_stack_or_teleop(monkeypatch):
    mobility = load("mobility")
    seen = recorded_includes(monkeypatch, mobility)
    context = LaunchContext()
    for name, default, _choices, _text in mobility.ARGUMENTS:
        context.launch_configurations[name] = default
    context.launch_configurations.update(domain="gazebo", include_sim="true", input="keyboard")
    mobility.setup(context)
    simulators = [given for given in seen if "drive_stack" in given]
    assert len(simulators) == 1
    assert (simulators[0]["drive_stack"], simulators[0]["teleop"], simulators[0]["teleop_gui"]) == (
        "false",
        "false",
        "false",
    )


def test_the_drive_stack_group_can_read_what_its_include_needs():
    sim = load("sim")
    entities = sim.generate_launch_description().entities
    (group,) = (a for a in entities if isinstance(a, GroupAction))
    context = LaunchContext()
    context.launch_configurations.update(
        drive_stack="true", names="renamed.yaml", rover_model="v82"
    )
    # the group does not forward, so run what it does before its include
    for action in group.execute(context):
        if type(action).__name__ == "IncludeLaunchDescription":
            break
        action.visit(context)
    assert context.launch_configurations["names"] == "renamed.yaml"
    assert context.launch_configurations["rover_model"] == "v82"


def test_the_model_gets_the_back_emf_of_the_motors_in_the_settings_file(tmp_path):
    settings = tmp_path / "gazebo.yaml"
    settings.write_text(
        "gazebo_adapter:\n  ros__parameters:\n"
        "    drive_motor: {gear_ratio: 50.0, resistance: 0.5}\n"
    )
    sim = load("sim")
    # N^2 kt ke / R, with the default motors where the file says nothing
    values = [float(a.split(":=")[1]) for a in sim.back_emf(settings)]
    assert values == pytest.approx([0.325703, 27.251033])
    motor = DRIVE_MOTOR
    assert MotorModel.torque(motor, 0.0, 1.0) == pytest.approx(-MotorModel.back_emf_damping(motor))
    settings.write_text("gazebo_adapter:\n  ros__parameters:\n    back_emf_in_physics: false\n")
    assert [float(a.split(":=")[1]) for a in sim.back_emf(settings)] == [0.0, 0.0]


def test_rover_model_v82_has_gains_controller_settings_and_geometry_of_its_own():
    sim = load("sim")
    assert sim.rover_files("old")[1:] == ("", "")
    files = [Path(path) for path in sim.rover_files("v82")]
    assert [f.name for f in files] == [
        "gazebo_drive_v82.yaml",
        "controllers_v82.yaml",
        "rover_kinematics.yaml",
    ]
    assert all(f.is_file() for f in files)
