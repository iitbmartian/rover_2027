"""arm_nodes.launch.py starts the arm nodes asked for, with their files and their exact names."""

import importlib.util
from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction

pytestmark = pytest.mark.unit

PATH = Path(get_package_share_directory("rover_arm_control")) / "launch" / "arm_nodes.launch.py"


def started(monkeypatch, **given):
    spec = importlib.util.spec_from_file_location("arm_nodes", PATH)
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


def test_by_default_it_starts_the_four_arm_nodes(monkeypatch):
    assert sorted(started(monkeypatch)) == ["arm_boards", "arm_ik", "arm_joint_control", "arm_mode"]


def test_nodes_picks_what_starts_and_refuses_another_package_node(monkeypatch):
    assert sorted(started(monkeypatch, nodes="arm_mode")) == ["arm_mode"]
    with pytest.raises(RuntimeError, match="not an arm node: swerve_kinematics"):
        started(monkeypatch, nodes="swerve_kinematics")


def test_the_own_files_come_first_then_given_files_and_the_clock(monkeypatch):
    seen = started(monkeypatch, params="/a/target.yaml", use_sim_time="true")
    parameters = seen["arm_joint_control"]["parameters"]
    assert [Path(p).name for p in parameters[:3]] == ["limits.yaml", "joint.yaml", "target.yaml"]
    assert parameters[3] == {"use_sim_time": True}


def test_the_placeholders_become_the_exact_names(monkeypatch):
    remaps = dict(started(monkeypatch)["arm_joint_control"]["remappings"])
    own = {name: exact for name, exact in remaps.items() if not name.startswith("hw/")}
    assert own == {
        "jog": "arm/jog",
        "mode_in_use": "arm/mode",
        "motor_command": "arm/motor_command",
        "joint_cmd": "arm/joint_cmd",
        "joint_targets": "arm/joint_targets",
        "joint_states": "arm/joint_states",
        "joint_health": "arm/joint_health",
    }


def test_arm_boards_loads_the_boards_file_and_names_every_board_topic(monkeypatch):
    seen = started(monkeypatch)["arm_boards"]
    assert [Path(p).name for p in seen["parameters"][:1]] == ["boards.yaml"]
    remaps = dict(seen["remappings"])
    assert remaps["motor_command"] == "arm/motor_command"
    assert remaps["arm_state"] == "arm/state"
    for board in ("wrist", "base", "gripper"):
        assert remaps[f"{board}_command"] == f"hw/{board}/controls_command"
        assert remaps[f"{board}_health"] == f"hw/{board}/health"
    assert not any(name.startswith(("shoulder", "elbow")) for name in remaps)  # arm_joints has them


def test_the_ik_loads_its_file_and_meets_the_joint_control_on_its_targets(monkeypatch):
    seen = started(monkeypatch)
    assert [Path(p).name for p in seen["arm_ik"]["parameters"][:1]] == ["ik.yaml"]
    targets = [
        dict(seen[n]["remappings"])["joint_targets"] for n in ("arm_ik", "arm_joint_control")
    ]
    assert targets == ["arm/joint_targets"] * 2


def test_on_the_rover_every_arm_board_command_goes_to_the_boards_command_mux(monkeypatch):
    remaps = started(monkeypatch)["arm_boards"]["remappings"]
    for board in ("wrist", "base", "gripper"):
        assert (f"hw/{board}/command", f"hw/{board}/controls_command") in remaps


def test_a_names_file_renames_an_exact_name_and_the_brake(monkeypatch, tmp_path):
    names = tmp_path / "names.yaml"
    names.write_text(yaml.safe_dump({"names": {"arm/jog": "left/jog", "safety/brake": "e"}}))
    remaps = dict(started(monkeypatch, names=str(names))["arm_joint_control"]["remappings"])
    assert remaps["jog"] == "left/jog"
    assert remaps["safety/brake"] == "e"
