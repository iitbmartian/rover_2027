"""Gear backlash: BacklashWatch, the steering filter on a simulated gear train with play, and the
fit of the play from a run forward, back and forward."""

import math

import pytest
from rover_drive_control.bench.sample_recorder import Sample
from rover_drive_control.calibration.calibration_fit import CalibrationFit, FitError
from rover_drive_control.estimation.backlash_watch import BacklashWatch
from rover_drive_control.estimation.steer_filter import SteerFilter, SteerFilterSettings

pytestmark = pytest.mark.unit

TURN = 2.0 * math.pi
PLAY = math.radians(4.0)
QUAD, MAGNET = 16128.0, 4096.0


def test_with_no_backlash_the_encoder_is_always_used():
    watch = BacklashWatch(0.0)
    assert not any(watch.update(c) for c in (0, 100, 50, 100))


def test_the_gap_is_open_after_a_turn_around_until_it_is_taken_up():
    watch = BacklashWatch(100.0)
    assert [watch.update(c) for c in (0, 60, 100, 200)] == [True, True, False, False]
    assert [watch.update(c) for c in (198, 190, 150, 100)] == [False, True, True, False]


def test_a_small_dither_stays_in_the_gap():
    watch = BacklashWatch(100.0)
    watch.update(0)
    watch.update(200)
    assert all(watch.update(c) for c in (170, 200, 170, 200))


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


def worst_error(backlash):
    steer = SteerFilter(SteerFilterSettings(backlash=backlash))
    worst = 0.0
    for i, (motor, out) in enumerate(gear_train(sweep())):
        magnet = round(out * MAGNET / TURN) % MAGNET
        estimate = steer.update(i * 0.01, magnet=magnet, encoder=round(motor * QUAD / TURN))
        if i > 50:
            worst = max(worst, abs(estimate.angle - out))
    return math.degrees(worst)


def test_the_filter_follows_the_output_through_every_turn_around():
    assert worst_error(PLAY) < 0.6
    assert worst_error(0.0) > 1.0  # what the play does when the filter does not know it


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
