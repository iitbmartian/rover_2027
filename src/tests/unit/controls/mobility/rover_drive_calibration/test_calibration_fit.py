"""CalibrationFit: the signs, zero and counts per turn that the recorded samples were made with."""

import pytest
from rover_drive_calibration.fits.calibration_fit import CalibrationFit, FitError
from rover_drive_calibration.samples.sample_recorder import Sample

pytestmark = pytest.mark.unit


def turning(magnet_sign=1, quad_sign=1, counts_per_turn=16128, turns=1.0, steps=100, start=4000):
    """Samples of a motor turned forward by `turns`, as a board with these sensors sends them."""
    found = []
    for i in range(steps + 1):
        angle = turns * i / steps
        magnet = (start + magnet_sign * round(angle * 4096)) % 4096
        count = (quad_sign * round(angle * counts_per_turn)) % 65536
        found.append(Sample(t=i * 0.01, encoder=count, magnet=magnet, current=0.5))
    return found


@pytest.mark.parametrize("magnet_sign,quad_sign", [(1, 1), (-1, 1), (1, -1), (-1, -1)])
def test_the_signs_are_those_of_the_sensors(magnet_sign, quad_sign):
    fit = CalibrationFit(turning(magnet_sign, quad_sign))
    assert fit.signs(command=1) == (magnet_sign, quad_sign)
    backwards = CalibrationFit(turning(magnet_sign, quad_sign)[::-1])
    assert backwards.signs(command=-1) == (magnet_sign, quad_sign)


def test_counts_per_turn_over_more_than_one_wrap():
    fit = CalibrationFit(turning(counts_per_turn=10562, turns=10.0, steps=1000))
    assert fit.counts_per_turn(10.0) == pytest.approx(10562, abs=1)


def test_the_zero_is_the_signed_reading_at_the_marked_pose():
    still = [Sample(t=i, magnet=4095 if i % 2 else 1) for i in range(20)]
    assert CalibrationFit(still).zero(1) == 0
    assert CalibrationFit([Sample(t=0, magnet=319)]).zero(-1) == 4096 - 319


def test_the_offset_between_the_sensors_and_the_current_at_rest():
    fit = CalibrationFit(turning())
    assert fit.relative_offset(1, 1, 16128) == pytest.approx(0.0, abs=1e-3)
    assert fit.current_offset() == 0.5


@pytest.mark.parametrize(
    "call", [lambda f: f.signs(1), lambda f: f.counts_per_turn(1.0), lambda f: f.zero(1)]
)
def test_too_few_values_or_too_little_motion_is_refused(call):
    with pytest.raises(FitError):
        call(CalibrationFit([Sample(t=0.0), Sample(t=1.0)]))
