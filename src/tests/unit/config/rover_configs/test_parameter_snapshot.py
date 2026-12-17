"""The parameter files rover_configs writes for the drivers, managers, supervisor and board nodes,
compared with the committed snapshot in support/snapshots/parameters (byte for byte)."""

import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[5]
CONFIGS = REPO / "configs"
SNAPSHOT = REPO / "src" / "tests" / "support" / "snapshots" / "parameters"
sys.path.insert(0, str(REPO / "src" / "config" / "rover_configs"))

from rover_configs.loader import ConfigLoader  # noqa: E402
from rover_configs.write_parameters import ParameterWriter  # noqa: E402

pytestmark = pytest.mark.unit


@pytest.fixture(scope="module")
def written(tmp_path_factory):
    folder = tmp_path_factory.mktemp("parameters")
    ParameterWriter(ConfigLoader(CONFIGS).load(), CONFIGS).write(folder)
    return {p.name: p.read_bytes() for p in folder.glob("*.yaml")}


def snapshots():
    return {p.name: p.read_bytes() for p in SNAPSHOT.glob("*.yaml")}


def test_the_same_nodes_get_a_file(written):
    assert sorted(written) == sorted(snapshots())
    assert len(written) == 21


@pytest.mark.parametrize("name", sorted(snapshots()))
def test_a_file_is_byte_identical_to_its_snapshot(written, name):
    assert written[name] == snapshots()[name]


def test_the_snapshot_covers_each_bus_the_supervisor_and_every_board():
    names = set(snapshots())
    assert {"can_bus_can0.yaml", "can_bus_can1.yaml", "can_manager_can0.yaml"} <= names
    assert {"can_manager_can1.yaml", "can_supervisor.yaml"} <= names
    for board in ("fr", "fl", "br", "bl", "wrist", "base", "shoulder", "elbow"):
        assert f"{board}_board.yaml" in names
    for board in ("wrist", "base", "shoulder", "elbow"):
        assert {f"{board}_sensor.yaml", f"{board}_actuator.yaml"} <= names
    for board in ("fr", "fl", "br", "bl"):  # a wheel has its board node only
        assert not {f"{board}_sensor.yaml", f"{board}_actuator.yaml"} & names
