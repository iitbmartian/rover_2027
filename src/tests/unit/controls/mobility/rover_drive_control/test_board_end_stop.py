"""What a board is told about its steering end stop, from the calibration and the joint's signs."""

import pytest
from rover_drive_control.calibration.board_end_stop import BoardEndStop
from rover_drive_control.calibration.wheel_calibration import MotorCalibration

pytestmark = pytest.mark.unit

VERIFIED = MotorCalibration(magnet_zero=319, verified=True)


def board_angle(stop, raw):
    """What the board works out: counts from the front in the direction of its command."""
    angle = ((-raw if stop.invert else raw) - stop.zero) % 4096
    return angle - 4096 if angle >= 2048 else angle


@pytest.mark.parametrize("magnet_sign", [1, -1])
@pytest.mark.parametrize("cmd_sign", [1, -1])
@pytest.mark.parametrize("read_sign", [1, -1])
def test_the_board_counts_in_the_direction_of_the_duty_it_is_sent(magnet_sign, cmd_sign, read_sign):
    calibration = MotorCalibration(magnet_zero=319, magnet_sign=magnet_sign, verified=True)
    stop = BoardEndStop.of(calibration, cmd_sign, read_sign, True)
    front = (magnet_sign * 319) % 4096  # the raw reading with the wheel straight
    assert board_angle(stop, front) == 0
    raw = (front + 100) % 4096
    joint = read_sign * ((calibration.magnet(raw) + 2048) % 4096 - 2048)
    assert board_angle(stop, raw) == cmd_sign * joint


def test_an_unverified_calibration_leaves_the_boards_own_zero():
    stop = BoardEndStop.of(MotorCalibration(magnet_zero=319), 1, 1, True)
    assert stop.zero == BoardEndStop.OWN_ZERO and stop.limit


def test_the_switch_reaches_the_board_with_or_without_a_verified_calibration():
    assert not BoardEndStop.of(VERIFIED, 1, 1, False).limit
    assert not BoardEndStop.of(MotorCalibration(), 1, 1, False).limit
