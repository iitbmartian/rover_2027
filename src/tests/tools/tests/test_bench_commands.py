"""The command rules of the Bench: runs of any board and wheel setpoints. No ROS."""

import math
import sys
from pathlib import Path

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "tools" / "pi"))
from bench.bench_commands import AxisSpeed, RunSchedule, SetpointBook, SetpointLimits
from bench.board_forms import ArmSigns, BoardForms

pytestmark = pytest.mark.unit

CONFIGS = Path(__file__).resolve().parents[4] / "configs"
FORMS = BoardForms.load(CONFIGS)


@pytest.fixture
def runs():
    return RunSchedule(FORMS, zero_frames=3)


def test_a_run_sends_its_values_until_its_time_is_up_then_zeros(runs):
    runs.start("br", {"drive": 0.3}, seconds=2.0, now=10.0)
    assert runs.tick(11.0) == {"br": {"drive": 0.3, "steer": 0.0}}
    for now in (12.5, 12.6, 12.7):
        assert runs.tick(now) == {"br": {"drive": 0.0, "steer": 0.0}}
    assert runs.tick(12.8) == {}  # the zero tail is over: the topic is left alone


def test_boards_of_any_class_run_on_their_own(runs):
    runs.start("fl", {"drive": -0.2, "steer": 0.1}, seconds=1.0, now=0.0)
    runs.start("wrist", {"motor2": 0.2}, seconds=2.0, now=0.0)
    runs.start("elbow", {"speed": -0.5}, seconds=2.0, now=0.0)
    assert runs.tick(0.5) == {
        "fl": {"drive": -0.2, "steer": 0.1},
        "wrist": {"motor1": 0.0, "motor2": 0.2},
        "elbow": {"speed": -0.5},
    }
    assert runs.tick(1.5)["fl"] == {"drive": 0.0, "steer": 0.0}
    assert runs.running("wrist") and not runs.running("fl")


def test_stop_and_stop_all_send_zeros_at_once(runs):
    for board in ("fl", "br", "base"):
        runs.start(board, {FORMS[board].boxes[0].name: 0.1}, seconds=1.0, now=0.0)
    runs.stop("br")
    assert runs.tick(0.1)["br"] == {"drive": 0.0, "steer": 0.0} and runs.running("fl")
    runs.stop_all()
    assert all(v == 0.0 for values in runs.tick(0.1).values() for v in values.values())
    assert runs.boards == ()


@pytest.mark.parametrize(
    ("board", "values", "seconds", "reason"),
    [
        ("br", {"drive": 0.5}, 1.0, "drive is at most 0.4"),
        ("br", {"steer": -0.41}, 1.0, "steer is at most 0.4"),
        ("br", {"drive": 0.0, "steer": 0.0}, 1.0, "every value is 0"),
        ("br", {"drive": 0.2}, 0.0, "above 0"),
        ("br", {"drive": 0.2}, 601.0, "600 s"),
        ("br", {"drive": 0.2, "steer": 0.1}, 6.0, "steer lasts at most 5 s"),
        ("br", {"drive": math.nan}, 1.0, "not a number"),
        ("br", {"drive": 0.2}, math.nan, "not a number"),
        ("br", {"speed": 0.2}, 1.0, "br has no speed"),
        ("wrist", {"motor1": 0.21}, 1.0, "motor1 is at most 0.2"),
        ("base", {"motor2": 0.1}, 2.1, "at most 2 s"),
        ("shoulder", {"speed": 0.6}, 1.0, "speed is at most 0.5 turn/s"),
        ("elbow", {"speed": 0.2}, 3.0, "at most 2 s"),
    ],
)
def test_a_run_beyond_the_limits_is_refused_with_the_reason(runs, board, values, seconds, reason):
    with pytest.raises(ValueError, match=reason):
        runs.start(board, values, seconds=seconds, now=0.0)
    assert runs.tick(0.0) == {}


def test_a_long_drive_only_run_is_allowed(runs):
    runs.start("br", {"drive": 0.4, "steer": 0.0}, seconds=300.0, now=0.0)
    assert runs.tick(299.0) == {"br": {"drive": 0.4, "steer": 0.0}}


def test_every_board_of_the_can_config_has_a_form():
    can = yaml.safe_load((CONFIGS / "can/boards.yaml").read_text(encoding="utf-8"))
    # the Bench has no form for the gripper yet: its servo needs a box the forms do not know
    assert set(FORMS) == set(can["boards"]) - {"gripper"}
    assert all(box.default <= box.max for form in FORMS.values() for box in form.boxes)


def test_max_duty_of_the_command_line_is_for_the_wheels_only():
    forms = BoardForms.load(CONFIGS, max_wheel_duty=0.9)
    assert {b.max for b in forms["fl"].boxes} == {0.9}
    assert {b.max for b in forms["wrist"].boxes} == {0.2}


def test_the_arm_signs_are_those_of_the_arm_controls():
    values = yaml.safe_load((CONFIGS / "arm/boards.yaml").read_text(encoding="utf-8"))
    values = values["arm_boards"]["ros__parameters"]
    values["motors"]["wrist_r"]["sign"] = -1.0
    values["axes"]["elbow"]["invert"] = True
    signs = ArmSigns(values)
    assert signs.of("wrist", "motor2") == -1.0 and signs.of("wrist", "motor1") == 1.0
    assert signs.of("elbow") == -1.0 and signs.of("shoulder") == 1.0


NUMBERS = ArmSigns.load(CONFIGS).odrive


def test_an_axis_is_started_at_zero_speed_and_turns_only_in_closed_loop():
    axis = AxisSpeed(NUMBERS, direction=-1.0)
    first = axis.command(0.2, axis_state=1, now=0.0)
    assert first == {
        "requested_state": 8, "control_mode": 2, "input_mode": 1, "input_velocity": 0.0,
    }  # fmt: skip
    assert axis.command(0.2, axis_state=1, now=0.1) is None  # it has been asked
    assert axis.command(0.2, axis_state=1, now=0.6) == first  # and is asked again
    running = axis.command(0.2, axis_state=8, now=0.7)
    assert running == {"input_velocity": -0.2, "control_mode": 2, "input_mode": 1}
    assert axis.command(0.2, axis_state=8, now=0.72) == {"input_velocity": -0.2}


def test_a_stop_holds_a_running_axis_and_never_starts_an_idle_one():
    axis = AxisSpeed(NUMBERS, direction=1.0)
    assert axis.command(0.0, axis_state=1, now=0.0) is None
    assert axis.command(0.0, axis_state=None, now=0.0) is None
    assert axis.command(0.0, axis_state=8, now=0.0)["input_velocity"] == 0.0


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
