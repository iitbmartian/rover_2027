"""The readings of the boards of any class, as the Bench shows them. No ROS."""

import math
import sys
from pathlib import Path
from types import SimpleNamespace as Msg

import pytest

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT / "tools" / "pi"))
from bench.board_book import BoardBook  # noqa: E402
from bench.board_forms import BoardForms  # noqa: E402

pytestmark = pytest.mark.unit
READY = Msg(ready=True, reason="", heartbeat_delay=0.004)


@pytest.fixture
def book():
    return BoardBook(BoardForms.load(ROOT / "configs"))


def motor(angle=math.nan, current=math.nan, limit1=-1, limit2=-1):
    return Msg(angle=angle, current=current, limit1=limit1, limit2=limit2)


def test_a_board_shows_the_fields_of_its_class_with_their_units(book):
    base = Msg(motor1=motor(1200.0, 512.0, limit1=1), motor2=motor(40.0, limit2=0))
    book.take_state("base", base, 10.0)
    book.take_health("base", READY, 10.0)
    text = "\n".join(book.lines("base", 10.1))
    for words in (
        "motor1.angle      1200 count",
        "motor1.current    512 adc",
        "LIMIT pressed",
        "free",
    ):
        assert words in text
    assert "motor2.current" not in text  # the base does not report it
    assert "ready, answers in 4 ms" in text
    assert book.plots("base", 10.1)[1] == ("motor2.angle", "count", 40.0)


def test_an_axis_says_its_state_in_words_and_an_error_blocks_it(book):
    book.take_health("elbow", READY, 0.0)
    book.take_state("elbow", Msg(axis_error=0, axis_state=8, procedure_result=-1), 0.0)
    text = "\n".join(book.lines("elbow", 0.1))
    assert "8 closed loop" in text and "n/a" in text and book.problem("elbow") == ""
    book.take_state("elbow", Msg(axis_error=0x20, axis_state=1, procedure_result=0), 0.2)
    assert book.problem("elbow") == "elbow reports error 0x20"


def test_a_silent_or_unready_board_takes_no_command(book):
    assert "not heard" in book.problem("wrist") and book.lines("wrist", 0.0)[0] == "no sensor data"
    book.take_health("wrist", Msg(ready=False, reason="no reply", heartbeat_delay=math.nan), 0.0)
    assert book.problem("wrist") == "wrist is not ready: no reply"


def test_an_old_reading_is_marked_and_not_drawn(book):
    book.take_state("wrist", Msg(motor1=motor(5.0), motor2=motor(6.0)), 0.0)
    assert "OLD" in "\n".join(book.lines("wrist", 2.0))
    assert [value for _, _, value in book.plots("wrist", 2.0)] == [None, None]
