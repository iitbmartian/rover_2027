"""PadControl: a stick axis, a button pair and a trigger pair as one value; WristMix: the wrist."""

import pytest
from rover_teleop.input.joy_frame import JoyFrame
from rover_teleop.input.pad_control import PadControl, WristMix
from rover_teleop.shaping.square_stick import SquareStick

pytestmark = pytest.mark.unit

REST = (0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0)  # the triggers (2, 5) rest at 1


def same(x):
    return x


def frame(axes=REST, pressed=()):
    return JoyFrame(tuple(axes), tuple(1 if i in pressed else 0 for i in range(11)))


def with_axis(i, value):
    axes = list(REST)
    axes[i] = value
    return axes


def test_a_button_pair_gives_plus_and_minus_one_and_zero_for_both_or_none():
    pair = PadControl(buttons=(2, 1))
    assert pair.value(frame(pressed=(2,)), same) == 1.0
    assert pair.value(frame(pressed=(1,)), same) == -1.0
    assert pair.value(frame(pressed=(1, 2)), same) == 0.0
    assert pair.value(frame(), same) == 0.0


def test_triggers_at_rest_give_zero_and_a_full_pull_gives_one():
    elbow = PadControl(triggers=(5, 2))
    assert elbow.value(frame(), same) == 0.0
    assert elbow.value(frame(with_axis(5, -1.0)), same) == 1.0
    assert elbow.value(frame(with_axis(2, -1.0)), same) == -1.0
    assert elbow.value(frame(with_axis(5, 0.0)), same) == 0.5


def test_an_axis_is_shaped_kept_in_range_and_inverted():
    shoulder = PadControl(axis=4, invert=True)
    assert shoulder.value(frame(with_axis(4, 0.5)), lambda x: x * 2) == -1.0
    assert shoulder.value(frame(with_axis(4, float("nan"))), same) == 0.0


def test_disabled_or_missing_indices_give_zero():
    assert not PadControl().used()
    assert PadControl(axis=20, buttons=(30, 31), triggers=(40, 41)).value(frame(), same) == 0.0


@pytest.mark.parametrize(
    ("same_way", "rotate", "tilt", "motors"),
    [
        (False, 1.0, 0.0, (1.0, 1.0)),
        (False, 0.0, 1.0, (1.0, -1.0)),
        (False, -1.0, 0.0, (-1.0, -1.0)),
        (True, 1.0, 0.0, (1.0, -1.0)),
        (True, 0.0, 1.0, (1.0, 1.0)),
        (False, 1.0, 1.0, (1.0, 0.0)),  # kept in range
    ],
)
def test_the_wrist_mix(same_way, rotate, tilt, motors):
    assert WristMix(same_way).motors(rotate, tilt) == motors


@pytest.mark.parametrize(
    ("x", "y", "squared"),
    [
        (0.7071, 0.7071, (1.0, 1.0)),  # a full diagonal of a round stick
        (0.3536, 0.3536, (0.5, 0.5)),  # half way along the diagonal
        (-0.7071, 0.7071, (-1.0, 1.0)),
        (0.6, 0.0, (0.6, 0.0)),  # straight is left as it is
        (0.0, 0.0, (0.0, 0.0)),
    ],
)
def test_the_square_stick(x, y, squared):
    assert SquareStick.pair(x, y) == pytest.approx(squared, abs=1e-3)


def test_the_drive_squares_forward_with_both_sideways_uses():
    assert SquareStick.drive(0.7071, 0.7071, 0.7071) == pytest.approx((1.0, 1.0, 1.0), abs=1e-3)
