"""The play of a gear train, fitted from a run forward, back and forward."""

import math

import pytest
from gear_train import GearTrain
from rover_joints.calibration.fits.calibration_fit import CalibrationFit, FitError
from rover_joints.calibration.samples.sample_recorder import Sample

pytestmark = pytest.mark.unit

TURN = 2.0 * math.pi
PLAY = math.radians(4.0)
QUAD, MAGNET = 16128.0, 4096.0


def recorded(path, play=PLAY):
    return [
        Sample(
            t=i * 0.01,
            encoder=round(motor * QUAD / TURN) % 65536,
            magnet=round(out * MAGNET / TURN) % 4096,
        )
        for i, (motor, out) in enumerate(GearTrain.positions(path, play))
    ]


@pytest.mark.parametrize("play", [0.0, math.radians(2.0), PLAY])
def test_the_fit_finds_the_play_the_gear_train_was_built_with(play):
    found = CalibrationFit(recorded(GearTrain.sweep(), play)).backlash(1, 1, QUAD)
    assert found == pytest.approx(math.degrees(play), abs=0.4)


def test_a_run_that_never_turns_around_gives_no_play():
    with pytest.raises(FitError, match="turn"):
        CalibrationFit(recorded(GearTrain.sweep()[:200])).backlash(1, 1, QUAD)
