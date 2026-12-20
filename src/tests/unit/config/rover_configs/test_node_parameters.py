"""NodeParameters: one parameter file per node, holding the values of that one node."""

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

BOARDS = ("fr", "fl", "br", "bl", "wrist", "base", "shoulder", "elbow", "gripper")


@pytest.fixture(scope="module")
def nodes():
    return NodeParameters(ConfigLoader(CONFIGS).load()).nodes()


def test_every_board_has_a_board_node_file_and_nothing_else(nodes):
    assert {n for n in nodes if n.endswith("_board")} == {f"{b}_board" for b in BOARDS}
    assert not [n for n in nodes if n.endswith(("_sensor", "_actuator"))]


def test_the_written_file_is_keyed_by_the_node_name(tmp_path):
    ParameterWriter(ConfigLoader(CONFIGS).load()).write(tmp_path)
    given = yaml.safe_load((tmp_path / "elbow_board.yaml").read_text())
    assert list(given) == ["elbow_board"]
    assert given["elbow_board"]["ros__parameters"]["board"] == "elbow"
    assert not (tmp_path / "elbow_actuator.yaml").exists()


def test_the_topics_of_the_drivers_and_the_supervisor_are_written_from_boards_yaml(nodes):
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
    assert nodes["elbow_board"]["rx_topic"] == "moved/elbow/rx"
    assert nodes["elbow_board"]["tx_topic"] == "moved/elbow/tx"
    assert nodes["elbow_board"]["health_topic"] == "moved/elbow/health"
