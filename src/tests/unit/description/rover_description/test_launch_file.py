"""description.launch.py starts robot_state_publisher with the model and the clock asked for."""

import importlib.util
from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction

pytestmark = pytest.mark.unit

PATH = Path(get_package_share_directory("rover_description")) / "launch" / "description.launch.py"


def load():
    spec = importlib.util.spec_from_file_location("description_launch", PATH)
    launch = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(launch)
    return launch


def started(monkeypatch, **given):
    launch = load()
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


def test_it_declares_a_clock_that_is_off_and_a_names_file():
    entities = load().generate_launch_description().entities
    declared = {e.name: e for e in entities if isinstance(e, DeclareLaunchArgument)}
    context = LaunchContext()
    for argument in declared.values():
        argument.execute(context)
    assert set(declared) == {"use_sim_time", "names", "model_arguments", "joint_states"}
    assert context.launch_configurations["use_sim_time"] == "false"


def test_it_starts_robot_state_publisher_with_the_model(monkeypatch):
    (node,) = started(monkeypatch)
    assert (node["package"], node["executable"]) == (
        "robot_state_publisher",
        "robot_state_publisher",
    )
    assert "robot_description" in node["parameters"][0]
    assert node["parameters"][0]["use_sim_time"] is False
    assert node["remappings"] == [("joint_states", "mobility/joint_states")]


def test_the_clock_and_the_renames_are_passed_on(monkeypatch, tmp_path):
    names = tmp_path / "names.yaml"
    names.write_text(
        yaml.safe_dump({"names": {"mobility/joint_states": "rover/joint_states", "tf": "tf"}})
    )
    (node,) = started(monkeypatch, use_sim_time="true", names=str(names))
    assert node["parameters"][0]["use_sim_time"] is True
    assert node["remappings"] == [
        ("joint_states", "rover/joint_states"),
        ("mobility/joint_states", "rover/joint_states"),
    ]


def test_a_simulator_gives_its_xacro_arguments_and_its_joint_states(monkeypatch):
    (node,) = started(
        monkeypatch,
        model_arguments="sim:=harmonic ros2_control:=true",
        joint_states="gz/joint_states",
    )
    assert node["remappings"] == [("joint_states", "gz/joint_states")]
