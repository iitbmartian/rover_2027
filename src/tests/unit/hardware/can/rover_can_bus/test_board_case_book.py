"""The case books of support/board_cases: every ODrive book loads, its frames fit a CAN frame, each
value has the field it becomes in the new messages, and the frames agree with the layouts of
configs/can (read by rover_configs, not by the nodes)."""

import sys
from pathlib import Path

import pytest
from board_case_book import BOARDS, BoardCaseBook, case_file

REPO = Path(__file__).resolve().parents[6]
sys.path.insert(0, str(REPO / "src" / "config" / "rover_configs"))

from rover_configs import ConfigLoader  # noqa: E402

pytestmark = pytest.mark.unit

CONFIG = ConfigLoader(REPO / "configs").load()
ODRIVE = CONFIG.can_class("odrive")


@pytest.mark.parametrize("board", BOARDS)
def test_a_book_loads_with_unique_cases_that_fit_a_frame(board):
    book = BoardCaseBook.of(board)
    assert book.node_id == CONFIG.node(board).node_id
    assert CONFIG.node(board).class_name == "odrive"
    assert book.rx and book.tx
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
                for key in set(values) - {"stamp"}:
                    assert f"{message}.{key}" in book.views, f"{case.id}: {message}.{key}"


@pytest.mark.parametrize("board", BOARDS)
def test_the_heartbeat_frames_decode_to_the_values_of_the_book_with_the_layout_of_configs(board):
    layout = ODRIVE.frame("heartbeat")
    checked = 0
    for case in BoardCaseBook.of(board).rx:
        if (case.type, len(case.data)) != (layout.type, layout.length):
            continue
        found = layout.decode(case.data)
        for row in case.expect.get("OdriveStatus", []):
            for name in ("axis_error", "axis_state", "procedure_result"):
                assert found[name] == row[name], f"{case.id}: {name}"
                checked += 1
    assert checked >= 5 * 3  # five heartbeat cases with three values


@pytest.mark.parametrize("board", BOARDS)
def test_the_commands_are_sent_in_the_frames_of_the_layout_of_configs(board):
    layouts = {f.type: f for f in ODRIVE.frames_to("tx")}
    seen = set()
    for case in BoardCaseBook.of(board).tx:
        for frame in case.expect:
            assert len(frame.data) == layouts[frame.type].length, case.id
            seen.add(frame.type)
    # state, mode, position and velocity: what the old nodes sent. The gains, the limits and the
    # clearing of errors came later and have their bytes in test_board_cases.py
    assert seen == {7, 11, 12, 13}


def test_the_chain_and_heartbeat_books_have_the_sections_the_tests_read():
    chains, heartbeats = case_file("chains"), case_file("heartbeats")
    assert set(chains) == {"wheel_command", "arm_chain"}
    assert set(heartbeats) == {"manager", "sensor", "odrive", "driver"}
    assert len(heartbeats["manager"]) >= 9
