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
    BOARD_NODES,
    BoardNodes,
    ConfigError,
    ConfigLoader,
    LaunchFiles,
)
from rover_configs.write_parameters import ParameterWriter  # noqa: E402

pytestmark = pytest.mark.unit

KINDS = ("wheel", "wrist", "base", "gripper", "odrive")


@pytest.fixture(scope="module")
def nodes(tmp_path_factory):
    folder = tmp_path_factory.mktemp("ros")
    config = ConfigLoader(REPO / "configs").load()
    ParameterWriter(config).write(folder)
    return BoardNodes(LaunchFiles(config, folder))


def test_every_kind_has_one_actuator_and_one_sensor_node():
    names = sorted(n.name for n in BOARD_NODES)
    assert names == sorted(f"{k}_{side}" for k in KINDS for side in ("actuator", "sensor"))


def test_the_plugin_and_executable_follow_the_node_name():
    wrist = next(n for n in BOARD_NODES if n.name == "wrist_actuator")
    assert (wrist.package, wrist.plugin, wrist.executable) == (
        "rover_actuators",
        "rover_actuators::WristActuatorNode",
        "wrist_actuator_node",
    )
    odrive = next(n for n in BOARD_NODES if n.name == "odrive_sensor")
    assert odrive.plugin == "rover_sensors::OdriveSensorNode"


def test_no_board_names_selects_every_node_of_the_side(nodes):
    chosen = nodes.select("actuator")
    assert sorted(n.board_class for n in chosen) == sorted(KINDS)
    assert {n.side for n in chosen} == {"actuator"}


def test_a_board_selects_the_node_of_its_class(nodes):
    assert [n.name for n in nodes.select("actuator", ["wrist", "gripper"])] == [
        "wrist_actuator",
        "gripper_actuator",
    ]
    assert [n.name for n in nodes.select("sensor", ["fr"])] == ["wheel_sensor"]
    assert [n.name for n in nodes.select(None, ["shoulder"])] == [
        "odrive_sensor",
        "odrive_actuator",
    ]


def test_an_unknown_board_is_refused(nodes):
    with pytest.raises(ValueError, match="nowhere"):
        nodes.select("actuator", ["nowhere"])


def test_the_files_come_in_the_order_a_later_one_wins(nodes):
    given = {"topics": "t", "arm_params": "a", "actuator_directions": "d", "sensor_directions": "s"}
    files = nodes.parameters("wrist_actuator", "arm_params", given.__getitem__)
    assert files[:3] == ["t", "a", "d"]
    assert files[3].endswith("wrist_actuator.yaml")
    assert len(files) == 4


def test_a_driver_has_no_directions_file(nodes):
    given = {"topics": "t", "arm_params": "a"}
    files = nodes.parameters("can_bus", "arm_params", given.__getitem__)
    assert files[:2] == ["t", "a"]


def test_the_wheel_sensor_gets_the_hash_of_the_configuration(nodes):
    pytest.importorskip("ament_index_python")  # the installed wheel configuration
    given = dict(topics="t", wheel_sensor_params="w", sensor_directions="s")
    files = nodes.parameters("wheel_sensor", "wheel_sensor_params", given.__getitem__)
    assert files[:3] == ["t", "w", "s"]
    assert Path(files[-1]).read_text().count("config_hash") == 1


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
    assert folders == {"can_manager": "~/.ros/can_log", "can_manager_can1": "~/.ros/can_log/can1"}


def test_the_temporary_files_of_a_launch_are_removed_when_it_ends(monkeypatch):
    removals = []
    monkeypatch.setattr(
        atexit, "register", lambda function, *args, **kw: removals.append((function, args, kw))
    )
    overridden = Path(LaunchFiles.override("node", {"a": 1.0}))
    renamed = Path(
        LaunchFiles._renamed(
            REPO / "src/hardware/can_bus/rover_can/config/can_topics.yaml", "can_bus", "can_bus_x"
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
