"""BoardNodes: which actuator and sensor nodes serve which boards, and their parameter files."""

import atexit
import shutil
import sys
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[5]
sys.path.insert(0, str(REPO / "src" / "config" / "rover_configs"))

from rover_configs import (  # noqa: E402
    BoardNode,
    BoardNodes,
    ConfigError,
    ConfigLoader,
    LaunchFiles,
)
from rover_configs.write_parameters import ParameterWriter  # noqa: E402

pytestmark = pytest.mark.unit

BOARDS = ("wrist", "shoulder", "elbow", "base")
TOPICS = REPO / "configs/can/names.yaml"


def board_nodes(configs, folder):
    config = ConfigLoader(configs).load()
    ParameterWriter(config).write(folder)
    return BoardNodes(LaunchFiles(config, folder))


@pytest.fixture(scope="module")
def nodes(tmp_path_factory):
    return board_nodes(REPO / "configs", tmp_path_factory.mktemp("ros"))


@pytest.fixture
def copy(tmp_path):
    shutil.copytree(REPO / "configs", tmp_path / "configs")
    return tmp_path / "configs"


def node(nodes, name):
    return next(n for n in nodes.all() if n.name == name)


def block(path, name):
    return yaml.safe_load(Path(path).read_text())[name]["ros__parameters"]


def test_every_board_has_one_sensor_and_one_actuator_node(nodes):
    names = [n.name for n in nodes.all()]
    assert names == [f"{b}_{side}" for b in BOARDS for side in ("sensor", "actuator")]
    assert len(names) == 2 * len(BOARDS)


def test_both_sides_run_one_executable_for_every_board(nodes):
    assert node(nodes, "elbow_actuator") == BoardNode(
        "rover_actuators",
        "rover_actuators::BoardActuatorNode",
        "board_actuator_node",
        "elbow_actuator",
        "arm_params",
        "odrive",
        "elbow",
    )
    wrist = node(nodes, "wrist_sensor")
    assert (wrist.package, wrist.plugin, wrist.executable) == (
        "rover_sensors",
        "rover_sensors::BoardSensorNode",
        "board_sensor_node",
    )
    assert (wrist.params, wrist.block, wrist.device) == (
        "arm_sensor_params",
        "wrist_sensor",
        "wrist",
    )


def test_the_wheel_boards_have_no_sensor_and_actuator_node(nodes):
    assert nodes.select(None, ["fr", "fl", "br", "bl"]) == []


def test_no_board_names_selects_every_node_of_the_side(nodes):
    chosen = nodes.select("actuator")
    assert [n.device for n in chosen] == list(BOARDS)
    assert {n.side for n in chosen} == {"actuator"}


def test_a_board_selects_its_own_nodes_only(nodes):
    assert [n.name for n in nodes.select("sensor", ["wrist"])] == ["wrist_sensor"]
    assert [n.name for n in nodes.select("actuator", ["wrist"])] == ["wrist_actuator"]
    assert [n.name for n in nodes.select(None, ["shoulder"])] == [
        "shoulder_sensor",
        "shoulder_actuator",
    ]
    assert [n.name for n in nodes.select("actuator", ["base", "wrist"])] == [
        "wrist_actuator",
        "base_actuator",
    ]


def test_an_unknown_board_is_refused_by_name(nodes):
    with pytest.raises(ValueError, match="nowhere"):
        nodes.select("actuator", ["wrist", "nowhere"])
    with pytest.raises(ValueError, match="wheel"):  # a class is no board
        nodes.select("sensor", ["wheel"])


def test_a_board_moved_to_another_bus_keeps_its_nodes(copy, tmp_path):
    file = copy / "can" / "boards.yaml"
    old = "    node_id: 9\n    bus: can1"
    file.write_text(file.read_text().replace(old, old.replace("can1", "can0")))
    moved = board_nodes(copy, tmp_path / "ros")
    assert [n.name for n in moved.select(None, ["wrist"])] == ["wrist_sensor", "wrist_actuator"]
    assert len(moved.all()) == 2 * len(BOARDS)


def test_a_board_added_gets_its_two_nodes(copy, tmp_path):
    file = copy / "can" / "boards.yaml"
    lines = "  wrist2:\n    class: wrist\n    node_id: 11\n    bus: can1\n"
    file.write_text(
        file.read_text() + lines + "    chip: to_be_confirmed\n    crystal_hz: to_be_confirmed\n"
    )
    added = board_nodes(copy, tmp_path / "ros")
    assert [n.name for n in added.all()][-2:] == ["wrist2_sensor", "wrist2_actuator"]
    assert [n.name for n in added.select("sensor", ["wrist2"])] == ["wrist2_sensor"]
    assert block(tmp_path / "ros" / "wrist2_sensor.yaml", "wrist2_sensor")["device"] == "wrist2"


def given_files(tmp_path, **files):
    """value(argument) of a launch: the shipped topics, and the files written here."""
    paths = {"topics": str(TOPICS)}
    for argument, content in files.items():
        path = tmp_path / f"{argument}.yaml"
        path.write_text(yaml.safe_dump(content))
        paths[argument] = str(path)
    return paths.__getitem__


def test_a_node_named_as_its_class_block_gets_the_files_themselves(nodes, tmp_path):
    value = given_files(tmp_path, arm_params={}, actuator_directions={})
    files = nodes.parameters(node(nodes, "wrist_actuator"), value)
    assert files[:3] == [str(TOPICS), value("arm_params"), value("actuator_directions")]
    assert files[3].endswith("wrist_actuator.yaml")
    assert len(files) == 4


def test_each_node_gets_the_block_of_its_class_under_its_own_name(nodes, tmp_path):
    settings = {"odrive_sensor": {"ros__parameters": {"check_period": 0.5, "a": {"b": 1, "c": 2}}}}
    settings["elbow_sensor"] = {"ros__parameters": {"check_period": 0.25, "a": {"c": 3}}}
    value = given_files(tmp_path, arm_sensor_params=settings, sensor_directions={})
    for board in ("shoulder", "elbow"):
        name = f"{board}_sensor"
        topics, params, directions, own = nodes.parameters(node(nodes, name), value)
        assert block(topics, name)["status_topic"] == "hw/arm/{device}/odrive_status"
        assert "/**" not in yaml.safe_load(Path(topics).read_text())
        assert block(own, name)["rx_topic"] == f"can/{board}/rx"
        assert directions == value("sensor_directions")  # no odrive_sensor block in it
        assert block(own, name)["device"] == board
    assert block(params, "elbow_sensor") == {"check_period": 0.25, "a": {"b": 1, "c": 3}}


def test_odrive_nodes_take_the_names_of_their_class(nodes, tmp_path):
    value = given_files(tmp_path, arm_params={}, actuator_directions={})
    topics = nodes.parameters(node(nodes, "elbow_actuator"), value)[0]
    assert block(topics, "elbow_actuator")["status_topic"] == "hw/arm/{device}/odrive_status"
    assert block(topics, "elbow_actuator")["command_topic"] == "arm_position_commands"


def test_a_configuration_that_is_not_consistent_writes_no_file(tmp_path):
    configs = tmp_path / "configs"
    shutil.copytree(REPO / "configs", configs)
    boards = configs / "can" / "boards.yaml"
    boards.write_text(boards.read_text().replace("node_id: 8", "node_id: 9", 1))  # the wrist's id
    with pytest.raises(ConfigError, match="node_id 9"):
        ParameterWriter(ConfigLoader(configs).load()).write(tmp_path / "ros")
    assert not (tmp_path / "ros").exists()


def test_each_manager_logs_into_a_folder_of_its_own(tmp_path):
    config = ConfigLoader(REPO / "configs").load()
    ParameterWriter(config).write(tmp_path)
    files = LaunchFiles(config, tmp_path)
    settings = REPO / "configs" / "can" / "manager.yaml"
    folders = {}
    for bus in files.buses():
        given = yaml.safe_load(Path(files.manager(bus, settings)[0]).read_text())
        folders[bus.manager] = given[bus.manager]["ros__parameters"]["log_dir"]
    assert folders == {
        "can_manager_can0": "~/.ros/can_log/can0",
        "can_manager_can1": "~/.ros/can_log/can1",
    }


def test_the_temporary_files_of_a_launch_are_removed_when_it_ends(monkeypatch):
    removals = []
    monkeypatch.setattr(
        atexit, "register", lambda function, *args, **kw: removals.append((function, args, kw))
    )
    overridden = Path(LaunchFiles.override("node", {"a": 1.0}))
    renamed = Path(
        LaunchFiles._renamed(
            REPO / "configs/can/names.yaml",
            "can_bus_can0",
            "can_bus_x",
        )
    )
    try:
        assert overridden.is_file() and renamed.is_file()
        assert len(removals) == 2
        for function, args, kw in removals:
            function(*args, **kw)
        assert not overridden.exists() and not renamed.exists()
    finally:
        overridden.unlink(missing_ok=True)
        renamed.unlink(missing_ok=True)
