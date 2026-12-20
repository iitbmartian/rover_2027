"""DriveCounter: the drive's quadrature counts become a wheel angle and speed."""

import math

import pytest
from rover_joints.wheels.drive.drive_counter import DriveCounter, DriveCounterSettings
from rover_joints.wheels.drive.speed_average import SpeedAverageSettings

pytestmark = pytest.mark.unit

TURN = 10562.0


def counter():
    return DriveCounter(DriveCounterSettings(ticks_per_rev=TURN))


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


def test_the_speed_is_the_step_from_the_reading_before_per_time():
    drive = counter()
    drive.update(1000, 0.0)
    drive.update(1040, 0.01)
    assert drive.update(1060, 0.02).speed == pytest.approx(20 / TURN * 2 * math.pi / 0.01)


def test_the_average_is_19_parts_of_the_last_speed_and_one_part_of_the_new_one():
    drive = averaged()
    speeds = [drive.update(count, 0.01 * i).speed for i, count in enumerate((0, 80, 200))]
    per_count = 2 * math.pi / TURN / 0.01
    assert speeds[2] == pytest.approx((19 * 80 + 120) / 20 * per_count)


def test_a_counter_that_restarts_is_no_motion():
    drive = averaged()
    drive.update(40000, 0.0)
    angle = drive.update(40080, 0.01).angle
    jumped = drive.update(0, 0.10)  # 40080 counts in 90 ms: no motor does that
    assert (jumped.angle, jumped.speed) == (angle, None)
    drive.counter_restarted()
    assert drive.update(500, 0.20).angle == angle
    assert drive.update(580, 0.21).angle == pytest.approx(angle + 80 / TURN * 2 * math.pi)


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
        raw = (raw + 900) % 65536
        total += 900 if i else 0  # the first count is the zero
        estimate = drive.update(raw, 0.010 * i)
    assert estimate.angle == pytest.approx(total / TURN * 2 * math.pi)


def averaged():
    return DriveCounter(
        DriveCounterSettings(
            ticks_per_rev=TURN,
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
    drive.configure(DriveCounterSettings(ticks_per_rev=TURN))
    assert drive.update(80, 0.02).speed == pytest.approx(80 / TURN * 2 * math.pi / 0.01)
