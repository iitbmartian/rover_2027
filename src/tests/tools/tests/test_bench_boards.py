"""The readings of every board as the Bench shows them. No ROS."""

import math
import sys
from pathlib import Path
from types import SimpleNamespace as Msg

import pytest

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT / "tools" / "pi"))
from bench.board_book import BoardBook  # noqa: E402
from bench.board_forms import BoardForms, Box  # noqa: E402

pytestmark = pytest.mark.unit
LOOPS = (Box("angle", "deg", 90.0), Box("speed", "rad/s", 4.0))


@pytest.fixture
def book():
    return BoardBook(BoardForms.load(ROOT / "configs", LOOPS))


def ready(**other):
    values = {
        "ready": True,
        "reason": "",
        "heartbeat_delay": 0.004,
        "config_hash": -1,
        "protocol_version": -1,
        "flags": [],
    }
    return Msg(**{**values, **other})


def motor(count=math.nan, current=math.nan, magnet=math.nan, limit1=-1, limit2=-1):
    return Msg(
        current=current,
        limit1=limit1,
        limit2=limit2,
        encoder=Msg(count=count),
        magnetic_encoder=Msg(count=magnet),
        imu=Msg(gyro_rate=math.nan),
    )


def test_a_wheel_shows_its_angle_and_speed_from_the_joint_states(book):
    book.take_joints({"fl_steer": math.radians(30)}, {"fl_drive": 1.5}, 10.0)
    lines = book.lines("fl", 10.1)
    assert lines[0].split() == ["M1", "steer", "+30.0", "deg"]
    assert lines[1].split() == ["M2", "drive", "+1.500", "rad/s"]
    assert book.angle("fl", 10.1) == pytest.approx(math.radians(30))
    angle, speed = book.plots("fl", 10.1)
    assert angle == ("angle", "deg", pytest.approx(30.0)) and speed == ("speed", "rad/s", 1.5)


def test_a_wheel_without_joint_states_says_why_and_still_shows_its_board(book):
    book.take_state("fl", Msg(motor1=motor(magnet=2048.0, current=0.3), motor2=motor(7.0)), 1.0)
    text = "\n".join(book.lines("fl", 1.0))
    assert "no joint states" in text
    assert "M1 magnet     2048 count" in text and "M1 current    0.3 A" in text
    assert "M2 encoder    7 count" in text
    assert book.angle("fl", 1.0) is None and book.plots("fl", 1.0)[0][2] is None


def test_old_joint_states_are_not_shown(book):
    book.take_joints({"fl_steer": 0.1}, {"fl_drive": 1.5}, 1.0)
    assert book.angle("fl", 2.0) is None and "no joint states" in book.lines("fl", 2.0)[0]


def test_a_drive_joint_that_is_left_out_is_unknown(book):
    book.take_joints({"fl_steer": 0.1}, {}, 1.0)
    assert book.lines("fl", 1.0)[1].endswith("n/a") and book.plots("fl", 1.0)[1][2] is None


def test_what_the_loops_ask_for_is_shown_while_it_is_fresh(book):
    book.take_joints({"fl_steer": 0.1}, {"fl_drive": 0.0}, 1.0)
    book.take_effort({"fl_steer": 0.1, "fl_drive": -0.25}, 1.0)
    assert "M1 +0.10  M2 -0.25" in "\n".join(book.lines("fl", 1.1))


def test_a_board_shows_only_what_it_sends_and_a_pressed_switch(book):
    book.take_state("base", Msg(motor1=motor(1200.0, 0.5, limit1=1, limit2=0), motor2=motor()), 1.0)
    book.take_health("base", ready(), 1.0)
    text = "\n".join(book.lines("base", 1.1))
    assert "M1 encoder    1200 count" in text and "1 LIMIT pressed, 2 free" in text
    assert "M2" not in text and "gyro" not in text
    assert "ready, answers in 4 ms" in text and "firmware" not in text
    assert book.plots("base", 1.1) == (("M1 encoder", "count", 1200.0),)


def test_the_firmware_and_the_flags_of_a_board_are_shown(book):
    book.take_state("br", Msg(motor1=motor(), motor2=motor()), 1.0)
    health = ready(config_hash=0x5476, protocol_version=3, flags=["motors_timed_out"])
    book.take_health("br", health, 1.0)
    text = "\n".join(book.lines("br", 1.0))
    assert "hash 0x5476  protocol 3" in text and "motors_timed_out" in text


def test_an_axis_says_its_state_in_words_and_an_error_blocks_it(book):
    book.take_health("elbow", ready(), 0.0)
    book.take_state("elbow", Msg(axis_error=0, axis_state=8, procedure_result=-1), 0.0)
    text = "\n".join(book.lines("elbow", 0.1))
    assert "8 closed loop" in text and "n/a" in text and book.problem("elbow") == ""
    book.take_state("elbow", Msg(axis_error=0x20, axis_state=1, procedure_result=0), 0.2)
    assert book.problem("elbow") == "elbow reports error 0x20"


def test_a_silent_or_unready_board_takes_no_command(book):
    assert "not heard" in book.problem("wrist") and book.lines("wrist", 0.0)[0] == "no board data"
    book.take_health("wrist", ready(ready=False, reason="no reply"), 0.0)
    assert book.problem("wrist") == "wrist is not ready: no reply"


def test_an_old_reading_is_marked_and_not_drawn(book):
    book.take_state("wrist", Msg(motor1=motor(5.0), motor2=motor(6.0)), 0.0)
    assert "OLD" in "\n".join(book.lines("wrist", 2.0))
    assert [value for _, _, value in book.plots("wrist", 2.0)] == [None, None]
