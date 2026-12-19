"""Gear backlash: PlayBand, the steering filter on a simulated gear train with play, and the
fit of the play from a run forward, back and forward."""

import math
import random

import pytest
from rover_drive_control.bench.sample_recorder import Sample
from rover_drive_control.calibration.calibration_fit import CalibrationFit, FitError
from rover_drive_control.estimation.play_band import PlayBand
from rover_drive_control.estimation.steer_filter import SteerFilter, SteerFilterSettings

pytestmark = pytest.mark.unit

TURN = 2.0 * math.pi
PLAY = math.radians(4.0)
QUAD, MAGNET = 16128.0, 4096.0


def test_with_no_play_the_encoder_is_always_used():
    band = PlayBand(0.0)
    assert [band.update(c) for c in (0, 100, 50, 100)] == [0.0, 0.0, 0.0, 0.0]
    assert band.aligned and band.touching


def test_the_band_lines_up_once_the_motor_turned_further_than_the_play_forward():
    band = PlayBand(100.0)
    band.update(0)
    band.update(99)
    assert not band.aligned and not band.touching
    assert band.update(100) == 0.0  # pressed forward: the output is where the encoder is
    assert band.aligned and band.touching


def test_the_band_lines_up_backward_with_the_output_a_whole_play_ahead():
    band = PlayBand(100.0)
    band.update(0)
    assert band.update(-100) == 100.0
    assert band.aligned and band.touching


def test_a_dither_smaller_than_the_play_never_lines_up():
    band = PlayBand(100.0)
    for count in (0, 60, 0, 60, -30, 60):
        band.update(count)
    assert not band.aligned


def test_the_offset_crosses_the_band_and_stops_at_its_ends():
    band = PlayBand(100.0)
    for count in (0, 200):
        band.update(count)
    assert [band.update(c) for c in (170, 100, 50, 80, 500)] == [30.0, 100.0, 100.0, 70.0, 0.0]


def test_the_encoder_counts_only_where_the_gears_touch():
    band = PlayBand(100.0)
    touching = []
    for count in (0, 200, 170, 100, 80, 110, 180):
        band.update(count)
        touching.append(band.touching)
    assert touching == [False, True, False, True, True, False, True]


def test_the_offset_stays_in_the_band_on_any_path():
    band, rng, count = PlayBand(100.0), random.Random(3), 0
    for _ in range(2000):
        count += rng.randint(-60, 60)
        assert 0.0 <= band.update(count) <= 100.0


def test_a_cleared_band_lines_up_again():
    band = PlayBand(100.0)
    for count in (0, 200):
        band.update(count)
    band.clear()
    assert not band.aligned
    band.update(200)
    assert band.update(90) == 100.0


def gear_train(path, play=PLAY):
    """(motor angle, output angle) along a motor path, the output dragged through the play."""
    out = path[0]
    for motor in path:
        out = min(max(out, motor - play / 2), motor + play / 2)
        yield motor, out


def sweep():
    """Forward 40 degrees, back 20, forward 20, at 20 degrees per second and 100 Hz."""
    path = [math.radians(0.2 * i) for i in range(200)]
    path += [path[-1] - math.radians(0.2 * i) for i in range(1, 100)]
    return path + [path[-1] + math.radians(0.2 * i) for i in range(1, 100)]


def worst_error(backlash, path=None, jump_at=None, settle=50):
    """Largest error in degrees after `settle` frames. jump_at: the frame at which the encoder
    loses 2000 counts."""
    steer = SteerFilter(SteerFilterSettings(backlash=backlash))
    worst = 0.0
    for i, (motor, out) in enumerate(gear_train(path or sweep())):
        magnet = round(out * MAGNET / TURN) % MAGNET
        lost = 2000 if jump_at is not None and i >= jump_at else 0
        estimate = steer.update(i * 0.01, magnet=magnet, encoder=round(motor * QUAD / TURN) - lost)
        if i > settle:
            worst = max(worst, abs(estimate.angle - out))
    return math.degrees(worst), steer


def test_the_filter_follows_the_output_through_every_turn_around():
    assert worst_error(PLAY)[0] < 0.6
    assert worst_error(0.0)[0] > 1.0  # what the play does when the filter does not know it


def test_the_play_is_no_slip():
    assert worst_error(PLAY)[1].slips == 0


def test_a_first_move_backward_is_followed_as_well():
    assert worst_error(PLAY, [-angle for angle in sweep()])[0] < 0.6


def test_many_turn_arounds_do_not_add_up():
    path = [math.radians(15.0 * math.sin(0.02 * i)) for i in range(6000)]
    assert worst_error(PLAY, path)[0] < 0.6


def test_a_bad_magnet_reading_at_the_line_up_fades():
    """The line up is the mean over the frames with the gears pressed, not one reading."""
    steer = SteerFilter(SteerFilterSettings(backlash=PLAY))
    path = [math.radians(20.0 * math.sin(0.009 * i)) for i in range(3000)]
    worst = 0.0
    for i, (motor, out) in enumerate(gear_train(path)):
        high = 12 if i < 30 else 0  # counts, about 1 degree, while the gears get pressed
        magnet = (round(out * MAGNET / TURN) + high) % MAGNET
        estimate = steer.update(i * 0.01, magnet=magnet, encoder=round(motor * QUAD / TURN))
        if i > 2000:
            worst = max(worst, abs(estimate.angle - out))
    assert math.degrees(worst) < 0.15


def test_a_parked_wheel_pushed_across_the_play_does_not_move_the_line_up():
    steer = SteerFilter(SteerFilterSettings(backlash=PLAY))
    forward = [math.radians(0.2 * i) for i in range(100)]
    again = [forward[-1] + math.radians(0.2 * i) for i in range(1, 100)]
    driven = [(motor, motor) for motor in forward]
    pushed = [(forward[-1], forward[-1] + PLAY)] * 2000  # the ground holds it there for 20 s
    taken_up = [(motor, max(motor, forward[-1] + PLAY)) for motor in again]
    errors = []
    for i, (motor, out) in enumerate([*driven, *pushed, *taken_up]):
        magnet = round(out * MAGNET / TURN) % MAGNET
        estimate = steer.update(i * 0.01, magnet=magnet, encoder=round(motor * QUAD / TURN))
        errors.append(abs(estimate.angle - out))
    # 2.5 degrees when the parked frames count; what is left fades with every turning frame
    assert math.degrees(max(errors[-50:])) < 0.3


def test_an_encoder_that_lost_counts_is_a_slip_and_is_lined_up_again():
    # the frame of the loss itself is off and reported as a fault; every later one is right
    worst, steer = worst_error(PLAY, jump_at=120, settle=120)
    assert steer.slips == 1
    assert worst < 0.6


def test_a_new_play_lines_the_encoder_up_again_while_the_filter_runs():
    steer = SteerFilter(SteerFilterSettings())
    worst = 0.0
    for i, (motor, out) in enumerate(gear_train(sweep())):
        if i == 60:
            steer.configure(SteerFilterSettings(backlash=PLAY))
        magnet = round(out * MAGNET / TURN) % MAGNET
        estimate = steer.update(i * 0.01, magnet=magnet, encoder=round(motor * QUAD / TURN))
        if i > 60:
            worst = max(worst, abs(estimate.angle - out))
    assert math.degrees(worst) < 0.6


def recorded(path, play=PLAY):
    return [
        Sample(
            t=i * 0.01,
            encoder=round(motor * QUAD / TURN) % 65536,
            magnet=round(out * MAGNET / TURN) % 4096,
        )
        for i, (motor, out) in enumerate(gear_train(path, play))
    ]


@pytest.mark.parametrize("play", [0.0, math.radians(2.0), PLAY])
def test_the_fit_finds_the_play_the_gear_train_was_built_with(play):
    found = CalibrationFit(recorded(sweep(), play)).backlash(1, 1, QUAD)
    assert found == pytest.approx(math.degrees(play), abs=0.4)


def test_a_run_that_never_turns_around_gives_no_play():
    with pytest.raises(FitError, match="turn"):
        CalibrationFit(recorded(sweep()[:200])).backlash(1, 1, QUAD)
