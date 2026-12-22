"""The command rules of the Bench: runs of any board and wheel setpoints. No ROS."""

import math
import sys
from pathlib import Path

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "tools" / "pi"))
from bench.bench_commands import RunSchedule, SetpointBook, SetpointLimits
from bench.board_forms import BoardForms

pytestmark = pytest.mark.unit

CONFIGS = Path(__file__).resolve().parents[4] / "configs"
FORMS = BoardForms.load(CONFIGS)


@pytest.fixture
def runs():
    return RunSchedule(FORMS)


def sent(runs, now):
    return {board: run.values for board, run in runs.tick(now).items()}


def test_a_run_gives_its_values_until_its_time_is_up(runs):
    runs.start("br", {"M2": 0.3}, seconds=2.0, now=10.0)
    assert sent(runs, 11.0) == {"br": {"M1": 0.0, "M2": 0.3}}
    assert sent(runs, 12.0) == {} and not runs.running("br")


def test_boards_of_any_class_run_on_their_own(runs):
    runs.start("fl", {"M2": -0.2, "M1": 0.1}, seconds=1.0, now=0.0)
    runs.start("wrist", {"M2": 0.2}, seconds=2.0, now=0.0)
    runs.start("elbow", {"Speed": -0.5}, seconds=2.0, now=0.0)
    assert sent(runs, 0.5) == {
        "fl": {"M1": 0.1, "M2": -0.2},
        "wrist": {"M1": 0.0, "M2": 0.2},
        "elbow": {"Speed": -0.5},
    }
    assert set(sent(runs, 1.5)) == {"wrist", "elbow"}


def test_a_stop_ends_one_board(runs):
    for board in ("fl", "br"):
        runs.start(board, {"M1": 0.1}, seconds=1.0, now=0.0)
    runs.stop("br")
    assert set(sent(runs, 0.1)) == {"fl"}


@pytest.mark.parametrize(
    ("board", "values", "seconds", "reason"),
    [
        ("br", {"M2": 1.01}, 1.0, "M2 is at most 1 duty"),
        ("br", {"M1": -1.01}, 1.0, "M1 is at most 1 duty"),
        ("br", {"M2": 0.0, "M1": 0.0}, 1.0, "every value is 0"),
        ("br", {"M2": 0.2}, 0.0, "above 0"),
        ("br", {"M2": 0.2}, 3601.0, "3600 s"),
        ("br", {"M2": 0.2, "M1": 0.1}, 61.0, "M1 lasts at most 60 s"),
        ("br", {"M2": math.nan}, 1.0, "not a number"),
        ("br", {"M2": 0.2}, math.nan, "not a number"),
        ("br", {"speed": 0.2}, 1.0, "br has no speed"),
        ("wrist", {"M1": 0.21}, 1.0, "M1 is at most 0.2"),
        ("base", {"M1": 0.1}, 30.1, "at most 30 s"),
        ("shoulder", {"Speed": 0.6}, 1.0, "Speed is at most 0.5 turn/s"),
        ("elbow", {"Speed": 0.2}, 31.0, "at most 30 s"),
    ],
)
def test_a_run_beyond_the_limits_is_refused_with_the_reason(runs, board, values, seconds, reason):
    with pytest.raises(ValueError, match=reason):
        runs.start(board, values, seconds=seconds, now=0.0)
    assert sent(runs, 0.0) == {}


def test_a_long_drive_only_run_at_full_duty_is_allowed(runs):
    runs.start("br", {"M2": 1.0, "M1": 0.0}, seconds=300.0, now=0.0)
    assert sent(runs, 299.0) == {"br": {"M1": 0.0, "M2": 1.0}}


def test_the_boxes_are_the_values_the_bench_node_takes():
    bench = yaml.safe_load((CONFIGS / "bench/boards.yaml").read_text(encoding="utf-8"))
    for board, form in bench["boards"].items():
        assert [b.field for b in FORMS[board].boxes] == bench["forms"][form]["boxes"]
    assert [b.name for b in FORMS["fl"].boxes] == ["M1", "M2"]  # steering, drive


def test_every_board_of_the_can_config_has_a_form():
    can = yaml.safe_load((CONFIGS / "can/boards.yaml").read_text(encoding="utf-8"))
    assert set(FORMS) == set(can["boards"])
    assert all(box.default <= box.max for form in FORMS.values() for box in form.boxes)


SET = SetpointLimits(steer_limit=math.radians(90), max_wheel_speed=4.0)


@pytest.fixture
def setpoints():
    return SetpointBook(SET)


def test_an_angle_and_a_speed_go_out_as_the_wheel_joints(setpoints):
    setpoints.set("br", angle=0.5, speed=2.0, measured_angle=0.0)
    names, position, velocity = setpoints.message()
    assert names == ["br_steer", "br_drive"]
    assert position[0] == 0.5
    assert velocity == [0.0, 2.0]


def test_a_speed_alone_holds_the_wheel_at_its_measured_angle(setpoints):
    setpoints.set("br", angle=None, speed=1.0, measured_angle=-0.3)
    assert setpoints.get("br").angle == -0.3


def test_an_angle_alone_has_zero_speed(setpoints):
    setpoints.set("br", angle=0.2, speed=None, measured_angle=0.0)
    assert setpoints.get("br").speed == 0.0


@pytest.mark.parametrize("measured", [None, math.nan])
def test_a_speed_alone_is_refused_without_a_measured_angle(setpoints, measured):
    with pytest.raises(ValueError, match="no steering angle"):
        setpoints.set("bl", angle=None, speed=1.0, measured_angle=measured)


def test_any_setpoint_is_refused_without_a_measured_angle(setpoints):
    # the loops give a wheel with no steering angle no effort on either motor
    with pytest.raises(ValueError, match="no steering angle"):
        setpoints.set("bl", angle=0.2, speed=0.0, measured_angle=None)


@pytest.mark.parametrize(
    ("angle", "speed", "reason"),
    [(math.radians(91), 0.0, "90 deg"), (0.0, 4.5, "4.0 rad/s"), (None, None, "an angle or")],
)
def test_a_setpoint_beyond_the_limits_is_refused(setpoints, angle, speed, reason):
    with pytest.raises(ValueError, match=reason):
        setpoints.set("br", angle=angle, speed=speed, measured_angle=0.0)
    assert setpoints.message() == ([], [], [])


def test_a_cleared_wheel_is_left_out(setpoints):
    setpoints.set("br", angle=0.1, speed=0.0, measured_angle=0.0)
    setpoints.set("fr", angle=0.1, speed=0.0, measured_angle=0.0)
    setpoints.clear("br")
    assert setpoints.message()[0] == ["fr_steer", "fr_drive"]
    setpoints.clear_all()
    assert setpoints.message() == ([], [], [])
