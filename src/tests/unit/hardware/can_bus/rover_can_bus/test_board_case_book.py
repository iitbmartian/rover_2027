"""The case books of support/board_cases: every book loads, its frames fit a CAN frame, its values
agree with the layouts of configs/can (read by rover_configs, not by the nodes), and each value of
today's messages has the field it becomes in the new ones."""

import math
import sys
from pathlib import Path

import pytest
import yaml
from board_case_book import BOARDS, BoardCaseBook, case_file

REPO = Path(__file__).resolve().parents[6]
sys.path.insert(0, str(REPO / "src" / "config" / "rover_configs"))

from rover_configs.wheel_boards.config_loader import ConfigLoader  # noqa: E402

pytestmark = pytest.mark.unit

WHEELS = ("fr", "fl", "br", "bl")
CONFIG = ConfigLoader(REPO / "configs").load()
FLAG_VIEWS = "WheelBoardState.flags"
SENSOR_FRAMES = ("motor1_sensors", "motor2_sensors")


def sent(book):
    """The frames of the commands that were sent once, in order."""
    return [f for c in book.tx if c.command.get("count", 1) == 1 for f in c.expect]


@pytest.mark.parametrize("board", BOARDS)
def test_a_book_loads_with_unique_cases_that_fit_a_frame(board):
    book = BoardCaseBook.of(board)
    assert book.node_id > 0 and book.rx and book.tx
    for cases in (book.rx, book.tx):
        assert len({c.id for c in cases}) == len(cases)
    assert all(len(c.data) <= 8 and 0 <= c.type < 32 for c in book.rx)
    assert all(0 <= f.type < 32 and len(f.data) <= 8 for c in book.tx for f in c.expect)


@pytest.mark.parametrize("board", BOARDS)
def test_every_value_that_a_case_expects_has_a_view(board):
    book = BoardCaseBook.of(board)
    for case in book.rx:
        for message, found in case.expect.items():
            for values in found:
                if isinstance(values, list):  # ls_base: one view for each place
                    assert f"{message}.0" in book.views and f"{message}.1" in book.views
                    continue
                for key in values:
                    if key == "stamp":
                        continue
                    flags = key == "flags" and any(v.startswith(FLAG_VIEWS) for v in book.views)
                    assert f"{message}.{key}" in book.views or flags, f"{case.id}: {message}.{key}"


@pytest.mark.parametrize("wheel", WHEELS)
def test_the_sensor_frames_decode_to_the_values_of_the_book_with_the_layouts_of_configs(wheel):
    layouts = {CONFIG.frame(name).type: CONFIG.frame(name) for name in SENSOR_FRAMES}
    checked = 0
    for case in BoardCaseBook.of(wheel).rx:
        layout = layouts.get(case.type)
        if layout is None or len(case.data) != layout.length:
            continue
        found = layout.decode(case.data)
        rows = [
            row for name in ("Motor1Sensors", "Motor2Sensors") for row in case.expect.get(name, [])
        ]
        for values in rows:
            checked += 1
            for name, value in values.items():
                if math.isnan(value):
                    assert found[name] is None, case.id
                else:
                    assert found[name] == pytest.approx(value, abs=1e-6), case.id
    assert checked == 6


@pytest.mark.parametrize("wheel", WHEELS)
def test_the_motors_frames_hold_the_duty_of_the_command_with_the_steering_sign(wheel):
    layout = CONFIG.frame("motors")
    book = BoardCaseBook.of(wheel)
    sign = -1.0 if book.meta["steer_invert"] else 1.0
    for case in book.tx:
        if case.command.get("count", 1) != 1 or not case.expect:
            continue
        found = layout.decode(case.expect[-1].data)
        assert found["drive"] == pytest.approx(case.command["drive"], abs=0.0006), case.id
        assert found["steer"] == pytest.approx(sign * case.command["steer"], abs=0.0006), case.id


@pytest.mark.parametrize("wheel", WHEELS)
def test_the_sequence_of_the_motors_frames_counts_from_one_without_a_gap(wheel):
    layout = CONFIG.frame("motors")
    frames = sent(BoardCaseBook.of(wheel))
    assert [layout.decode(f.data)["sequence"] for f in frames] == list(range(1, len(frames) + 1))


def test_the_config_hash_of_each_wheel_is_the_one_in_the_snapshot():
    snapshot = REPO / "src" / "tests" / "support" / "snapshots" / "config_hash.yaml"
    hashes = yaml.safe_load(snapshot.read_text())
    assert {w: BoardCaseBook.of(w).meta["config_hash"] for w in WHEELS} == hashes


def test_the_chain_and_heartbeat_books_have_the_sections_the_tests_read():
    chains, heartbeats = case_file("chains"), case_file("heartbeats")
    assert set(chains) == {"wheel_command", "wheel_feedback", "arm_chain"}
    assert set(heartbeats) == {"manager", "sensor", "odrive", "driver"}
    assert len(heartbeats["manager"]) >= 9
