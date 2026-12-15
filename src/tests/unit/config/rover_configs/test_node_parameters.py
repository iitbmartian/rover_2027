"""NodeParameters: one parameter file per node, holding the values of that one node."""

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

BOARDS = ("fr", "fl", "br", "bl", "wrist", "base", "shoulder", "elbow")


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
    assert given["elbow_board"]["ros__parameters"]["device"] == "elbow"
    assert not (tmp_path / "elbow_actuator.yaml").exists()
