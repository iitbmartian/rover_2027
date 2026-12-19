"""Gear backlash: BacklashWatch, and the steering filter on a simulated gear train with play."""

import math

import pytest
from gear_train import GearTrain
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


def worst_error(backlash):
    steer = SteerFilter(SteerFilterSettings(backlash=backlash))
    worst = 0.0
    for i, (motor, out) in enumerate(GearTrain.positions(GearTrain.sweep(), PLAY)):
        magnet = round(out * MAGNET / TURN) % MAGNET
        estimate = steer.update(i * 0.01, magnet=magnet, encoder=round(motor * QUAD / TURN))
        if i > 50:
            worst = max(worst, abs(estimate.angle - out))
    return math.degrees(worst)


def test_the_filter_follows_the_output_through_every_turn_around():
    assert worst_error(PLAY) < 0.6
    assert worst_error(0.0) > 1.0  # what the play does when the filter does not know it
