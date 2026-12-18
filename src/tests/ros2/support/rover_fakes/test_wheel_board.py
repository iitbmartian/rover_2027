"""The fake wheel board speaks the frames of configs/ and behaves as the firmware contract says."""

import math

import pytest
from rover_fakes.wheels.wheel_board import FakeWheelBoard

pytestmark = pytest.mark.ros


def run(board, start, seconds, drive=0.0, steer=0.0):
    """Command and step the board."""
    motors = board.can.frame("motors")
    for i in range(int(seconds / 0.005)):
        now = start + i * 0.005
        board.receive(motors.type, motors.encode(drive=drive, steer=steer, sequence=1), now)
        board.step(0.005, now)


def switches(board, now):
    """(limit1, limit2) of the steering frame."""
    (_, data), _ = board.sensors(now)
    values = board.can.frame("motor1_sensors").decode(data)
    return int(values["limit1"]), int(values["limit2"])


def state(board, now):
    ((_, data),) = board.receive(board.type_of("heartbeat"), bytes([3, 4]), now)
    values = board.can.frame("heartbeat_reply").decode(data)
    assert values["sum"] == 7
    return int(values["state"])


def test_restarted_until_a_while_after_the_first_reply():
    board = FakeWheelBoard("fl")
    assert state(board, 10.0) & 1
    assert not state(board, 11.1) & 1
    board.reboot()
    assert state(board, 12.0) & 1


def test_the_motors_stop_without_commands():
    board = FakeWheelBoard("fl")
    run(board, 0.0, 0.5, drive=0.5)
    assert board.drive.vel > 1.0
    for i in range(400):
        board.step(0.005, 1.0 + i * 0.005)
    assert board.drive.vel == pytest.approx(0.0, abs=0.01)


def test_a_limit_switch_blocks_that_way_only():
    board = FakeWheelBoard("fr")
    run(board, 0.0, 6.0, steer=1.0)
    assert board.limits == (True, False) and switches(board, 6.0) == (1, 0)
    stopped = board.steer.pos
    run(board, 6.0, 0.5, steer=1.0)
    assert board.steer.pos == pytest.approx(stopped)
    run(board, 6.5, 0.1, steer=-1.0)
    assert board.steer.pos < stopped and board.limits == (False, False)


def test_the_sensor_frames_carry_counts_of_the_motion():
    board = FakeWheelBoard("fl")
    run(board, 0.0, 1.0, drive=0.5, steer=0.2)
    (steer_type, steer), (drive_type, drive) = board.sensors(1.0)
    assert (steer_type, drive_type) == (12, 13)
    steer = board.can.frame("motor1_sensors").decode(steer)
    drive = board.can.frame("motor2_sensors").decode(drive)
    turn = 2.0 * math.pi
    assert steer["magnet"] == round(board.steer.pos / turn * 4096) % 4096
    assert drive["encoder"] == round(board.drive.pos / turn * 10562) % 65536
    assert drive["magnet"] is None and drive["rate"] is None
