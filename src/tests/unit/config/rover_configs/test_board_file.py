"""BoardFile reads configs/bio/biobox.yaml whole, and names the key or the file that is wrong."""

import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[5]
sys.path.insert(0, str(REPO / "src" / "config" / "rover_configs"))

from rover_configs import BoardFile  # noqa: E402

pytestmark = pytest.mark.unit


def test_the_board_file_gives_the_ports_of_the_firmware():
    board = BoardFile.load()
    assert (board.require("feed_port"), board.require("control_port")) == (5000, 5001)


def test_the_values_cannot_be_changed():
    with pytest.raises(TypeError):
        BoardFile.load().values["feed_port"] = 1


def test_a_missing_board_value_names_the_key(tmp_path):
    path = tmp_path / "biobox.yaml"
    path.write_text("biobox:\n  ros__parameters:\n    feed_port: 5000\n")
    with pytest.raises(ValueError, match="control_port is missing"):
        BoardFile.load(path).require("control_port")


def test_a_file_without_the_block_is_refused(tmp_path):
    path = tmp_path / "biobox.yaml"
    path.write_text("other: {}\n")
    with pytest.raises(ValueError, match="no biobox.ros__parameters"):
        BoardFile.load(path)


def test_an_empty_file_is_refused(tmp_path):
    path = tmp_path / "biobox.yaml"
    path.write_text("")
    with pytest.raises(ValueError, match="no biobox.ros__parameters"):
        BoardFile.load(path)
