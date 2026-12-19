"""The bench window's newest reading of each wheel, and its text. No ROS."""

import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "tools" / "pi"))
from bench.wheel_book import BoardHealth, WheelBook, WheelText
from bench.wheel_frames import HeartbeatReply, LimitState, MotorsSent, SensorCheck

pytestmark = pytest.mark.unit


@pytest.fixture
def book():
    return WheelBook(("fl", "fr", "bl", "br"), stale_after=0.5)


def state(book, now, angle=0.1, speed=2.0, flags=1):
    book.take_state("br", angle, speed, math.nan, math.nan, flags, now)


def test_a_wheel_never_heard_has_no_reading(book):
    view = book.view("br", 1.0)
    assert view.state is None and view.stale


def test_the_newest_state_is_kept_with_its_age(book):
    state(book, 1.0, angle=0.1)
    state(book, 1.02, angle=0.2)
    view = book.view("br", 1.1)
    assert view.state.angle == 0.2
    assert view.state_age == pytest.approx(0.08)
    assert not view.stale


def test_an_old_state_is_stale(book):
    state(book, 1.0)
    assert book.view("br", 1.6).stale


def test_the_rate_counts_the_states_of_the_last_second(book):
    for i in range(50):
        state(book, 10.0 + i * 0.02)
    assert book.view("br", 11.0).rate == pytest.approx(50, abs=1)


def test_the_text_shows_every_value_in_degrees_and_names_the_flags(book):
    state(book, 1.0, angle=math.radians(30), speed=1.5, flags=1 | 2 | 16)
    book.take_reply("br", HeartbeatReply(0b100000, 1, 0x5476, 9, 2, ("motors_timed_out",)), 1.0)
    book.take_limit("br", LimitState(left=True, right=False), 1.0)
    book.take_sent("br", MotorsSent(0.25, -0.1, 12), 1.0)
    book.take_check("br", SensorCheck.from_bytes(bytes([0x20, 5, 1, 0])), 1.0)
    text = "\n".join(WheelText.lines(book.view("br", 1.05)))
    assert "+30.0 deg" in text
    assert "+1.500 rad/s" in text
    assert "current   n/a" in text  # not calibrated on the boards
    assert "LIMIT LEFT" in text and "filter fault" in text
    assert "motors_timed_out" in text and "0x5476" in text and "overflows 2" in text
    assert "drive +0.25" in text and "steer -0.10" in text
    assert "magnet ok" in text


def test_the_text_says_when_nothing_came(book):
    text = "\n".join(WheelText.lines(book.view("br", 1.0)))
    assert "no sensor data" in text
    assert "no heartbeat reply" in text


def test_an_unknown_angle_reads_as_unknown(book):
    state(book, 1.0, angle=math.nan)
    text = "\n".join(WheelText.lines(book.view("br", 1.0)))
    assert "steer     unknown" in text


def test_a_long_check_problem_is_cut_short(book):
    book.take_check("br", None, 1.0, "ssh to someone@somewhere failed: " + "x" * 100)
    line = WheelText.lines(book.view("br", 1.0))[-1]
    assert len(line) < 70 and line.endswith("...")


def heard(book, at, last_age=0.02, ready=True, reason=""):
    health = BoardHealth(ready, reason, last_age, 1, 0x1234, ("steer_cut",))
    book.take_health("br", health, at)


def test_the_heartbeat_holds_when_the_frames_are_dropped(book):
    book.take_reply("br", HeartbeatReply(0, 1, 0x5476, 9, 0, ()), 1.0)
    heard(book, 3.0)
    view = book.view("br", 3.1)
    assert view.heartbeat_age == pytest.approx(0.12)
    assert "LOST" not in "\n".join(WheelText.lines(view))


def test_the_board_node_alone_is_enough_for_the_heartbeat(book):
    heard(book, 3.0)
    text = "\n".join(WheelText.lines(book.view("br", 3.1)))
    assert "0x1234" in text and "steer_cut" in text and "no heartbeat" not in text


def test_a_heartbeat_that_is_really_lost_reads_as_lost(book):
    heard(book, 3.0, last_age=4.0, ready=False, reason="no reply")
    assert "LOST" in "\n".join(WheelText.lines(book.view("br", 3.1)))


def test_a_board_that_never_replied_has_no_heartbeat(book):
    heard(book, 3.0, last_age=math.nan, ready=False, reason="never heard")
    assert "no heartbeat reply" in "\n".join(WheelText.lines(book.view("br", 3.1)))
