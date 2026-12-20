"""The arm boards on the panel's Overview: readings, commands, graphs and words. No ROS."""

import math
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(REPO / "tools"))
from panel.data.arm_readings import ArmReadings, Unwrap  # noqa: E402

pytestmark = pytest.mark.unit
NAN = math.nan


class Clock:
    now = 100.0

    def __call__(self):
        return self.now


@pytest.fixture
def arm():
    clock = Clock()
    readings = ArmReadings(clock, ArmReadings.motor_names(REPO))
    readings.clock = clock
    return readings


def view(arm, board):
    return next(v for v in arm.views() if v.name == board)


def test_every_arm_board_has_a_view_before_anything_is_heard(arm):
    names = [v.name for v in arm.views()]
    assert names == ["shoulder", "elbow", "base", "wrist", "gripper"]
    assert not any(v.fresh for v in arm.views())


def test_a_board_shows_its_encoder_current_switch_and_command(arm):
    arm.board("wrist", {"M1": (500.0, 65536.0, 0.4, 0, 0), "M2": (7.0, 65536.0, NAN, 0, 1)})
    arm.command({"wrist_r": -0.2})
    arm.command({"shoulder_pitch_joint": 0.3})
    first, second = view(arm, "wrist").motors
    assert (first.place, first.amps, first.asked, first.pressed) == (500.0, 0.4, None, ())
    assert (second.place, second.amps, second.asked, second.pressed) == (7.0, None, -0.2, (2,))
    assert first.place_trace.values == (500.0,)
    assert view(arm, "shoulder").asked == 0.3


def test_an_axis_says_its_state_and_an_error_goes_first(arm):
    arm.axis("elbow", 8, 0)
    assert view(arm, "elbow").axis == "closed loop"
    arm.axis("elbow", 1, 0x20)
    assert view(arm, "elbow").axis == "error 0x20"


def test_old_values_are_not_shown_as_new(arm):
    arm.board("base", {"M1": (5.0, 65536.0, 0.1, 1, 0), "M2": (NAN, NAN, NAN, -1, -1)})
    arm.command({"base_1": 0.1})
    arm.clock.now += 1.5
    (motor,) = view(arm, "base").motors
    assert not view(arm, "base").fresh
    assert (motor.place, motor.asked, motor.pressed) == (None, None, ())


def test_a_count_goes_on_through_the_wrap_in_both_directions():
    count = Unwrap()
    taken = [count.take(c, 65536.0) for c in (65530.0, 4.0, 65530.0, 60000.0)]
    assert taken == [65530.0, 65540.0, 65530.0, 60000.0]
    assert count.take(NAN, 65536.0) is None
