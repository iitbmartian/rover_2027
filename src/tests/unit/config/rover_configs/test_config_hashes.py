"""The config hash of each STM32 board: which boards have one, which changes move it, and the values
the boards are flashed with. A test that fails on the values means: a reflash of those boards."""

import shutil
import sys
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[5]
CONFIGS = REPO / "configs"
SNAPSHOT = REPO / "src" / "tests" / "support" / "snapshots" / "config_hash.yaml"
sys.path.insert(0, str(REPO / "src" / "config" / "rover_configs"))

from rover_configs import ConfigHashes, ConfigLoader  # noqa: E402
from rover_configs.config_hash import main  # noqa: E402

pytestmark = pytest.mark.unit

BOARDS = ("fr", "fl", "br", "bl", "wrist", "base", "gripper")


def hashes(folder=CONFIGS):
    return ConfigHashes(ConfigLoader(folder).load()).all()


@pytest.fixture
def moved(tmp_path):
    """moved(old, new, file): the boards whose hash changes with that edit of configs/can."""
    shutil.copytree(CONFIGS, tmp_path / "configs")

    def boards(old, new, file="boards.yaml"):
        path = tmp_path / "configs" / "can" / file
        text = path.read_text(encoding="utf-8")
        assert old in text
        path.write_text(text.replace(old, new, 1), encoding="utf-8")
        before, after = hashes(), hashes(tmp_path / "configs")
        return {board for board in before if before[board] != after[board]}

    return boards


def test_the_hashes_are_those_the_boards_are_flashed_with():
    assert hashes() == yaml.safe_load(SNAPSHOT.read_text(encoding="utf-8"))


def test_every_stm32_board_has_its_own_hash_of_16_bits_and_an_odrive_none():
    found = hashes()
    assert tuple(sorted(found)) == tuple(sorted(BOARDS))
    assert len(set(found.values())) == len(BOARDS)
    assert all(0 < value < 65536 for value in found.values())  # 0: never set in the firmware


def test_a_node_id_moves_the_hash_of_its_board_alone(moved):
    assert moved("node_id: 5", "node_id: 8") == {"base"}


def test_a_frame_a_status_bit_and_a_timing_move_the_hash_of_every_board(moved):
    assert moved("motor1.encoder: {offset: 2", "motor1.encoder: {offset: 3") == set(BOARDS)
    assert moved("limit1: 1, limit2: 2", "limit1: 2, limit2: 1") == set(BOARDS)
    assert moved("timeout: 0.2              #", "timeout: 0.3              #") == set(BOARDS)


def test_the_servo_moves_the_hash_of_the_gripper_alone(moved):
    assert moved(
        "servo: {offset: 5, type: uint8, full: 255", "servo: {offset: 5, type: uint8, full: 100"
    ) == {"gripper"}


def test_the_bit_rate_moves_the_hash_of_the_boards_on_that_bus(moved):
    assert moved("bitrate: 500000", "bitrate: 250000", "buses.yaml") == {"fr", "fl", "br", "bl"}


@pytest.mark.parametrize(
    "old,new",
    [
        ("type: uint8, unit: adc}", "type: uint8, unit: count}"),
        ('reason: "protocol version {value}"', 'reason: "version {value}"'),
        ("state_depth: ", "state_depth: 1"),
        ("value_max: 255", "value_max: 100"),
        ("chip: stm32f401ccu", "chip: stm32f411ceu"),
    ],
    ids=["a unit", "a reason", "a queue depth", "the numbers of a request", "the chip"],
)
def test_what_does_not_cross_the_wire_moves_no_hash(moved, old, new):
    assert moved(old, new) == set()


def test_the_command_prints_a_line_for_each_board(capsys, monkeypatch):
    monkeypatch.setattr(
        ConfigHashes, "installed", classmethod(lambda cls: cls(ConfigLoader(CONFIGS).load()))
    )
    main()
    lines = capsys.readouterr().out.splitlines()
    assert [line.split()[0] for line in lines] == list(hashes())
    assert lines[0].split()[1] == f"0x{hashes()['fr']:04x}"
