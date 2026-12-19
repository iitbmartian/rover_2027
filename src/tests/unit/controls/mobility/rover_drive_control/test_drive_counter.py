"""DriveCounter: the drive's quadrature counts become a wheel angle and speed."""

import math

import pytest
from rover_drive_control.estimation.drive_counter import DriveCounter, DriveCounterSettings
from rover_drive_control.estimation.speed_average import SpeedAverageSettings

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


def averaged():
    return DriveCounter(
        DriveCounterSettings(
            ticks_per_rev=TURN,
            rate_window=0.01,
            average=SpeedAverageSettings(new_weight=0.05, weight_period=0.01),
        )
    )


@pytest.mark.parametrize("step", [80, -80])
def test_the_wrap_of_the_counter_is_no_jump_in_the_averaged_speed(step):
    drive, steady = averaged(), step / TURN * 2 * math.pi / 0.01
    raw, speeds = (65000 if step > 0 else 500), []
    for i in range(40):  # 3200 counts, over 65535 to 0 or back
        speeds.append(drive.update(raw % 65536, 0.01 * i).speed)
        raw += step
    assert speeds[0] is None
    assert speeds[1:] == pytest.approx([steady] * 39)


def test_a_wheel_that_speeds_up_shows_it_without_a_jerk():
    drive = averaged()
    for i in range(10):
        drive.update(0, 0.01 * i)
    full = 80 / TURN * 2 * math.pi / 0.01
    first = drive.update(80, 0.10).speed
    assert first == pytest.approx(0.05 * full)
    for i in range(2, 60):
        last = drive.update(80 * i, 0.09 + 0.01 * i).speed
    assert 0.94 * full < last < full


def test_the_angle_is_not_averaged():
    drive = averaged()
    drive.update(0, 0.0)
    assert drive.update(80, 0.01).angle == pytest.approx(80 / TURN * 2 * math.pi)


def test_after_a_long_gap_the_average_starts_again():
    drive = averaged()
    drive.update(0, 0.0)
    drive.update(80, 0.01)
    assert drive.update(90, 10.0).speed is None
    assert drive.update(90, 10.01).speed == 0.0


def test_a_new_weight_applies_while_the_counter_runs():
    drive = averaged()
    drive.update(0, 0.0)
    drive.update(0, 0.01)
    drive.configure(DriveCounterSettings(ticks_per_rev=TURN, rate_window=0.01))
    assert drive.update(80, 0.02).speed == pytest.approx(80 / TURN * 2 * math.pi / 0.01)
