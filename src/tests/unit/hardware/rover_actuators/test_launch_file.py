"""actuators.launch.py starts one node per board, or those of the boards named."""

import importlib.util
from pathlib import Path

import pytest
import rover_configs.board_launch as board_launch
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction

pytestmark = pytest.mark.unit

PATH = Path(get_package_share_directory("rover_actuators")) / "launch" / "actuators.launch.py"
# the boards of configs/can/boards.yaml that still have an actuator node
BOARDS = ["wrist", "base", "shoulder", "elbow"]


def load():
    spec = importlib.util.spec_from_file_location("actuators_launch", PATH)
    launch = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(launch)
    return launch


def started(monkeypatch, **given):
    """{node name: the arguments of its Node action}, from the default arguments and `given`."""
    seen = {}
    monkeypatch.setattr(board_launch, "Node", lambda **kw: seen.setdefault(kw["name"], kw))
    entities = load().generate_launch_description().entities
    context = LaunchContext()
    for entity in entities:
        if isinstance(entity, DeclareLaunchArgument):
            entity.execute(context)
    context.launch_configurations.update(given)
    for entity in entities:
        if isinstance(entity, OpaqueFunction):
            entity.execute(context)
    return seen


def test_it_declares_boards_respawn_and_its_files():
    declared = {
        e.name
        for e in load().generate_launch_description().entities
        if isinstance(e, DeclareLaunchArgument)
    }
    assert {"boards", "respawn", "topics", "actuator_directions"} <= declared


def test_it_starts_every_actuator_node_by_default(monkeypatch):
    nodes = started(monkeypatch)
    assert sorted(nodes) == sorted(f"{board}_actuator" for board in BOARDS)
    assert {n["package"] for n in nodes.values()} == {"rover_actuators"}
    assert {n["executable"] for n in nodes.values()} == {"board_actuator_node"}


def test_each_odrive_has_a_node_of_its_own(monkeypatch):
    nodes = started(monkeypatch, boards="shoulder, elbow")
    assert sorted(nodes) == ["elbow_actuator", "shoulder_actuator"]


def test_the_wheel_boards_get_no_actuator_node(monkeypatch):
    assert started(monkeypatch, boards="fr, fl, br, bl") == {}


def test_boards_picks_only_the_nodes_that_serve_them(monkeypatch):
    nodes = started(monkeypatch, boards="wrist, base")
    assert sorted(nodes) == ["base_actuator", "wrist_actuator"]


def test_an_unknown_board_stops_the_launch(monkeypatch):
    with pytest.raises(ValueError, match="nowhere"):
        started(monkeypatch, boards="nowhere")


def test_each_node_gets_the_names_its_file_and_its_configs_file(monkeypatch):
    nodes = started(monkeypatch, boards="wrist")
    names = [Path(p).name for p in nodes["wrist_actuator"]["parameters"]]
    assert names == ["names.yaml", "arm.yaml", "directions.yaml", "wrist_actuator.yaml"]


@pytest.mark.parametrize(
    ("argument", "block", "new"),
    [
        ("arm_params", "odrive", "odrive_actuator or odrive_sensor"),
    ],
)
def test_a_file_with_an_old_node_block_stops_the_launch(
    monkeypatch, tmp_path, argument, block, new
):
    old = tmp_path / "old.yaml"
    old.write_text(f"{block}:\n  ros__parameters: {{brake_hold: false}}\n")
    with pytest.raises(RuntimeError, match=new):
        started(monkeypatch, **{argument: str(old)})


def test_a_misspelt_direction_stops_the_launch(monkeypatch, tmp_path):
    path = tmp_path / "directions.yaml"
    path.write_text("wrist_actuator: {ros__parameters: {vel_x: {invert: true}}}\n")
    with pytest.raises(RuntimeError, match="not a setting of"):
        started(monkeypatch, actuator_directions=str(path))
