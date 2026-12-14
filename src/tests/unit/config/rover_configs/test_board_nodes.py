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

BOARDS = ("fr", "fl", "br", "bl", "wrist", "shoulder", "elbow", "base", "gripper")
TOPICS = REPO / "src/hardware/can_bus/rover_can/config/can_topics.yaml"
HASHES = {"fr": 11, "fl": 22, "br": 33, "bl": 44}


def board_nodes(configs, folder):
    config = ConfigLoader(configs).load()
    ParameterWriter(config).write(folder)
    return BoardNodes(LaunchFiles(config, folder), lambda: HASHES)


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
    assert len(names) == 18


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
    fr = node(nodes, "fr_sensor")
    assert (fr.package, fr.plugin, fr.executable) == (
        "rover_sensors",
        "rover_sensors::BoardSensorNode",
        "board_sensor_node",
    )
    assert (fr.params, fr.block, fr.device) == ("wheel_sensor_params", "wheel_sensor", "fr")


def test_no_board_names_selects_every_node_of_the_side(nodes):
    chosen = nodes.select("actuator")
    assert [n.device for n in chosen] == list(BOARDS)
    assert {n.side for n in chosen} == {"actuator"}


def test_a_board_selects_its_own_nodes_only(nodes):
    assert [n.name for n in nodes.select("sensor", ["fr"])] == ["fr_sensor"]
    assert [n.name for n in nodes.select("actuator", ["fr"])] == ["fr_actuator"]
    assert [n.name for n in nodes.select(None, ["shoulder"])] == [
        "shoulder_sensor",
        "shoulder_actuator",
    ]
    assert [n.name for n in nodes.select("actuator", ["gripper", "wrist"])] == [
        "wrist_actuator",
        "gripper_actuator",
    ]


def test_an_unknown_board_is_refused_by_name(nodes):
    with pytest.raises(ValueError, match="nowhere"):
        nodes.select("actuator", ["fr", "nowhere"])
    with pytest.raises(ValueError, match="wheel"):  # a class is no board
        nodes.select("sensor", ["wheel"])


def test_a_board_moved_to_another_bus_keeps_its_nodes(copy, tmp_path):
    file = copy / "can" / "nodes.yaml"
    old = "fr: {node_id: 1, bus: can0"
    file.write_text(file.read_text().replace(old, old.replace("can0", "can1")))
    moved = board_nodes(copy, tmp_path / "ros")
    assert [n.name for n in moved.select(None, ["fr"])] == ["fr_sensor", "fr_actuator"]
    assert len(moved.all()) == 18


def test_a_board_added_gets_its_two_nodes(copy, tmp_path):
    file = copy / "can" / "nodes.yaml"
    line = "  wrist2: {node_id: 11, bus: can1, class: wrist, chip: to_be_confirmed, "
    file.write_text(file.read_text() + line + "crystal_hz: to_be_confirmed}\n")
    wrist = (copy / "boards" / "wrist.yaml").read_text()
    (copy / "boards" / "wrist2.yaml").write_text(wrist.replace("board: wrist", "board: wrist2"))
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
    settings = {"wheel_sensor": {"ros__parameters": {"check_period": 0.5, "a": {"b": 1, "c": 2}}}}
    settings["bl_sensor"] = {"ros__parameters": {"check_period": 0.25, "a": {"c": 3}}}
    value = given_files(tmp_path, wheel_sensor_params=settings, sensor_directions={})
    for wheel in ("fr", "bl"):
        name = f"{wheel}_sensor"
        topics, params, directions, own, hashed = nodes.parameters(node(nodes, name), value)
        assert block(topics, name)["state_topic"] == "hw/drive/{device}/wheel_state"
        assert block(topics, "/**")["rx_topic"] == "can/{device}/rx"
        assert directions == value("sensor_directions")  # no wheel_sensor block in it
        assert block(own, name)["device"] == wheel
        assert block(hashed, name) == {"config_hash": HASHES[wheel]}
    assert block(params, "bl_sensor") == {"check_period": 0.25, "a": {"b": 1, "c": 3}}


def test_odrive_nodes_take_the_names_of_their_class(nodes, tmp_path):
    value = given_files(tmp_path, arm_params={}, actuator_directions={})
    topics = nodes.parameters(node(nodes, "elbow_actuator"), value)[0]
    assert block(topics, "elbow_actuator")["status_topic"] == "hw/arm/{device}/odrive_status"
    assert block(topics, "elbow_actuator")["command_topic"] == "arm_position_commands"


def test_only_wheel_sensors_get_a_config_hash(nodes, tmp_path):
    value = given_files(tmp_path, wheel_params={}, actuator_directions={})
    files = nodes.parameters(node(nodes, "fr_actuator"), value)
    assert files[-1].endswith("fr_actuator.yaml")


def test_a_configuration_that_is_not_consistent_writes_no_file(tmp_path):
    configs = tmp_path / "configs"
    shutil.copytree(REPO / "configs", configs)
    nodes = configs / "can" / "nodes.yaml"
    nodes.write_text(nodes.read_text().replace("node_id: 8", "node_id: 9", 1))  # the wrist's id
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
            REPO / "src/hardware/can_bus/rover_can/config/can_topics.yaml",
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
