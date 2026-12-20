"""SweepFit: the gear coupling and the rate sensor's scale of a recorded steering sweep, and
what is refused. The sweeps are made here with known values."""

import math

import pytest
from rover_joints.calibration.fits.calibration_fit import FitError
from rover_joints.calibration.fits.sweep_fit import SweepFit
from rover_joints.calibration.samples.sample_recorder import Sample

pytestmark = pytest.mark.unit

COUNTS = 16128.0  # steering quadrature counts per turn
COUPLING = 5200.0  # drive counts per steering turn, made up for the test
SCALE = 1.25  # rad/s of the true rate per raw unit


def sweep(quad_sign=1, drive_sign=1, gyro_sign=1, coupling=COUPLING, passes=4, span=270.0):
    """(steering samples, drive samples) of a wheel turned end to end at 45 deg/s, 100 Hz."""
    steps = int(span / 0.45)
    steer, drive = [], []
    for k in range(passes):
        way = 1 if k % 2 == 0 else -1
        for i in range(steps):
            turned = span * (i if way > 0 else steps - i) / steps  # deg, the calibrated direction
            t = len(steer) * 0.01
            count = (65000 + quad_sign * round(turned * COUNTS / 360.0)) % 65536
            rate = way * math.radians(45.0)
            steer.append(Sample(t=t, encoder=count, magnet=0.0, rate=gyro_sign * rate / SCALE))
            added = coupling * turned / 360.0
            drive.append(Sample(t=t, encoder=(1000 + drive_sign * round(added)) % 65536))
    return steer, drive


@pytest.mark.parametrize("quad_sign", [1, -1])
@pytest.mark.parametrize("drive_sign", [1, -1])
def test_the_coupling_is_found_in_the_calibrated_direction(quad_sign, drive_sign):
    steer, drive = sweep(quad_sign=quad_sign, drive_sign=drive_sign)
    found = SweepFit(steer, drive, quad_sign=quad_sign, counts_per_turn=COUNTS)
    assert found.coupling(drive_sign) == pytest.approx(COUPLING, rel=0.01)


def test_a_drive_that_does_not_follow_the_steering_gives_no_coupling():
    steer, drive = sweep(coupling=0.0)
    found = SweepFit(steer, drive, quad_sign=1, counts_per_turn=COUNTS)
    assert abs(found.coupling(1)) < 5.0


@pytest.mark.parametrize("quad_sign", [1, -1])
@pytest.mark.parametrize("gyro_sign", [1, -1])
def test_the_rate_sensor_sign_and_scale_are_found(quad_sign, gyro_sign):
    steer, drive = sweep(quad_sign=quad_sign, gyro_sign=gyro_sign)
    found = SweepFit(steer, drive, quad_sign=quad_sign, counts_per_turn=COUNTS)
    # the calibrated rate is magnet_sign * gyro_sign * scale * raw: with a magnet that counts
    # the calibrated way, gyro_sign is the sign of the raw rate against the turn
    sign, scale = found.gyro(magnet_sign=1)
    assert (sign, scale) == (gyro_sign, pytest.approx(SCALE, rel=0.02))


def test_a_steering_that_hardly_moved_is_refused():
    steer, drive = sweep(span=3.0)
    with pytest.raises(FitError, match="moved"):
        SweepFit(steer, drive, quad_sign=1, counts_per_turn=COUNTS)


def test_samples_without_a_drive_count_are_refused():
    steer, _ = sweep()
    with pytest.raises(FitError, match="drive"):
        SweepFit(steer, [Sample(t=0.0)] * len(steer), quad_sign=1, counts_per_turn=COUNTS).coupling(
            1
        )
