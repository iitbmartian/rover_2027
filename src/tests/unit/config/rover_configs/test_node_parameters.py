"""NodeParameters: one parameter file per board node, holding the values of that one board."""

import shutil
import sys
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[5]
CONFIGS = REPO / "configs"
sys.path.insert(0, str(REPO / "src" / "config" / "rover_configs"))

from rover_configs import ConfigLoader, NodeParameters  # noqa: E402
from rover_configs.write_parameters import ParameterWriter  # noqa: E402

pytestmark = pytest.mark.unit

BOARDS = {
    **{w: ("wheel", i) for i, w in enumerate(("fr", "fl", "br", "bl"), 1)},
    "wrist": ("wrist", 9),
    "shoulder": ("odrive", 6),
    "elbow": ("odrive", 7),
    "base": ("base", 8),
}


@pytest.fixture(scope="module")
def nodes():
    return NodeParameters(ConfigLoader(CONFIGS).load()).nodes()


def test_every_board_has_a_sensor_and_an_actuator_file(nodes):
    boards = {n for n in nodes if n.endswith(("_sensor", "_actuator"))}
    assert boards == {f"{b}_{side}" for b in BOARDS for side in ("sensor", "actuator")}
    assert len(boards) == 2 * len(BOARDS)


@pytest.mark.parametrize("side", ["sensor", "actuator"])
@pytest.mark.parametrize("board", sorted(BOARDS))
def test_a_node_file_names_its_board_class_and_node_id(nodes, board, side):
    values = nodes[f"{board}_{side}"]
    assert (values["device"], values["class"], values["node_id"]) == (board, *BOARDS[board])
    assert values["id_shift"] == 5


def test_a_wheel_node_holds_one_node_id_and_no_map(nodes):
    for side in ("sensor", "actuator"):
        assert isinstance(nodes[f"br_{side}"]["node_id"], int)
    assert set(nodes["fr_sensor"]) >= {"protocol_version", "state_bits", "sensors", "limit"}
    assert set(nodes["fr_actuator"]) >= {"motors"}
    assert "heartbeat" not in nodes["fr_actuator"]  # can_bus sends it
    assert "config_hash" not in nodes["fr_sensor"]  # the launch adds it, see test_board_nodes


def test_each_odrive_node_has_its_axis_in_the_order_of_boards_yaml(nodes):
    for side in ("sensor", "actuator"):
        assert nodes[f"shoulder_{side}"]["axis"] == 1
        assert nodes[f"elbow_{side}"]["axis"] == 2
    shoulder = nodes["shoulder_actuator"]
    assert "devices" not in shoulder and "node_ids" not in shoulder
    assert (shoulder["gear_ratio"], shoulder["zero_offset_turns"]) == (100.0, 0.0)


def test_the_odrive_axis_follows_the_order_of_the_boards(tmp_path):
    shutil.copytree(CONFIGS, tmp_path / "configs")
    file = tmp_path / "configs" / "can" / "boards.yaml"
    text = file.read_text()
    shoulder, elbow, base = (text.index(f"  {name}:\n") for name in ("shoulder", "elbow", "base"))
    file.write_text(text[:shoulder] + text[elbow:base] + text[shoulder:elbow] + text[base:])
    nodes = NodeParameters(ConfigLoader(tmp_path / "configs").load()).nodes()
    assert (nodes["elbow_actuator"]["axis"], nodes["shoulder_actuator"]["axis"]) == (1, 2)


def test_the_written_file_is_keyed_by_the_node_name(tmp_path):
    ParameterWriter(ConfigLoader(CONFIGS).load()).write(tmp_path)
    given = yaml.safe_load((tmp_path / "fl_actuator.yaml").read_text())
    assert list(given) == ["fl_actuator"]
    assert given["fl_actuator"]["ros__parameters"]["device"] == "fl"
    assert not (tmp_path / "wheel_actuator.yaml").exists()


def test_the_topics_of_every_board_are_written_from_boards_yaml(nodes):
    for board in BOARDS:
        assert nodes[f"{board}_sensor"]["rx_topic"] == f"can/{board}/rx"
        assert nodes[f"{board}_actuator"]["tx_topic"] == f"can/{board}/tx"
        assert "tx_topic" not in nodes[f"{board}_sensor"]
        assert "rx_topic" not in nodes[f"{board}_actuator"]
    for driver in ("can_bus_can0", "can_bus_can1"):
        assert nodes[driver]["rx_topic"] == "can/{device}/rx"
        assert nodes[driver]["tx_topic"] == "can/{device}/tx"
    assert nodes["can_supervisor"]["rx_topic"] == "can/{device}/rx"
    assert nodes["can_supervisor"]["tx_topic"] == "can/{device}/tx"
    assert nodes["can_supervisor"]["health_topic"] == "hw/{device}/health"
    assert not {"rx_topic", "tx_topic"} & set(nodes["can_manager_can0"])


def test_one_rename_in_boards_yaml_moves_every_node_that_names_a_board_topic(tmp_path):
    shutil.copytree(CONFIGS, tmp_path / "configs")
    file = tmp_path / "configs" / "can" / "boards.yaml"
    file.write_text(
        file.read_text()
        .replace("rx: can/{board}/rx", "rx: moved/{board}/rx")
        .replace("tx: can/{board}/tx", "tx: moved/{board}/tx")
        .replace("health: hw/{board}/health", "health: moved/{board}/health")
    )
    nodes = NodeParameters(ConfigLoader(tmp_path / "configs").load()).nodes()
    assert nodes["can_bus_can1"]["rx_topic"] == "moved/{device}/rx"
    assert nodes["can_supervisor"]["health_topic"] == "moved/{device}/health"
    assert nodes["elbow_sensor"]["rx_topic"] == "moved/elbow/rx"
    assert nodes["elbow_actuator"]["tx_topic"] == "moved/elbow/tx"
