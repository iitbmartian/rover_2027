"""DriveCounter: the drive's quadrature counts become a wheel angle and speed."""

import math

import pytest
from rover_drive_control.estimation.drive_counter import DriveCounter, DriveCounterSettings

pytestmark = pytest.mark.unit

TURN = 10562.0


def counter(window=0.04):
    return DriveCounter(DriveCounterSettings(ticks_per_rev=TURN, rate_window=window))


def test_the_first_sample_is_angle_zero_and_no_speed():
    estimate = counter().update(65530, 0.0)
    assert estimate.angle == 0.0
    assert estimate.speed is None


def test_example_c_88_counts_in_10_ms_over_the_wrap_is_5_235_rad_per_s():
    drive = counter()
    drive.update(65530, 0.0)
    estimate = drive.update(82, 0.010)
    assert estimate.angle == pytest.approx(88 / TURN * 2 * math.pi)
    assert estimate.speed == pytest.approx(5.235, abs=0.001)


def test_the_speed_runs_over_the_window_so_one_count_is_not_a_spike():
    drive = counter(window=0.04)
    for i in range(5):
        drive.update(1000 + (1 if i == 2 else 0) * 1, 0.01 * i)  # a single count at i == 2
    estimate = drive.update(1001, 0.05)
    assert abs(estimate.speed) <= 1 / TURN * 2 * math.pi / 0.04 + 1e-9


def test_a_backward_wheel_has_a_negative_speed_and_angle():
    drive = counter()
    drive.update(100, 0.0)
    estimate = drive.update(12, 0.010)
    assert estimate.speed < 0
    assert estimate.angle < 0


def test_the_angle_goes_on_over_many_wraps():
    drive = counter()
    raw, total = 0, 0
    for i in range(400):
        raw = (raw + 9000) % 65536
        total += 9000 if i else 0  # the first count is the zero
        estimate = drive.update(raw, 0.010 * i)
    assert estimate.angle == pytest.approx(total / TURN * 2 * math.pi)
