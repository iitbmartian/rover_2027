"""MotorCalibration and AgreementCheck: raw board counts to calibrated values, and whether the two
angle sensors of the steering move together."""

import pytest
from rover_drive_control.calibration.agreement_check import AgreementCheck, AgreementSettings
from rover_drive_control.calibration.harmonic_correction import HarmonicCorrection
from rover_drive_control.calibration.wheel_calibration import MotorCalibration

pytestmark = pytest.mark.unit


def test_the_default_calibration_changes_nothing():
    plain = MotorCalibration()
    assert plain.magnet(100) == 100 and plain.count(65530) == 65530
    assert plain.rate(0.5) == 0.5 and plain.current(-1.5) == -1.5


@pytest.mark.parametrize("raw,sign,found", [(10, 1, 3802), (319, 1, 15), (10, -1, 3782)])
def test_the_magnet_is_signed_then_zeroed_and_wraps(raw, sign, found):
    calibration = MotorCalibration(magnet_zero=304, magnet_sign=sign)
    assert calibration.magnet(raw) == found


@pytest.mark.parametrize("sign", [1, -1])
def test_the_harmonics_change_the_angle_but_not_the_zero(sign):
    harmonics = HarmonicCorrection(a1=40.0, b1=-15.0, a2=8.0, b2=3.0)
    calibration = MotorCalibration(magnet_zero=304, magnet_sign=sign, harmonics=harmonics)
    raw_zero = sign * 304 % 4096
    assert calibration.magnet(raw_zero) == pytest.approx(0.0, abs=1e-9)
    raw = (raw_zero + 2048) % 4096
    moved = harmonics.at(raw) - harmonics.at(raw_zero)
    assert calibration.magnet(raw) == pytest.approx(2048 - sign * moved)


def test_an_inverted_count_wraps_at_65536_and_the_rate_turns_over():
    calibration = MotorCalibration(quad_sign=-1, magnet_sign=-1)
    assert calibration.count(1) == 65535 and calibration.count(0) == 0
    assert calibration.rate(0.5) == -0.5


def test_the_current_is_offset_then_scaled():
    assert MotorCalibration(current_offset=0.5, current_gain=2.0).current(2.0) == 3.0


def check(limit=100.0, hold=3):
    return AgreementCheck(AgreementSettings(limit=limit, hold=hold, quad_counts_per_turn=16128))


def test_sensors_that_move_together_agree_across_both_wraps():
    agreement = check()
    for step in range(200):
        magnet = (4000 + 16 * step) % 4096
        agreement.take(magnet, 16 * step * 16128 / 4096)
    assert not agreement.disagrees


def test_a_still_wheel_agrees():
    agreement = check()
    for _ in range(50):
        agreement.take(10, 500.0)
    assert not agreement.disagrees


def test_a_dead_count_is_found_and_stays_found():
    agreement = check()
    for step in range(30):
        agreement.take(10 * step, 0.0)
    assert agreement.disagrees
    agreement.take(0, 0.0)
    assert agreement.disagrees


def test_one_bad_sample_is_not_a_disagreement():
    agreement = check()
    agreement.take(0, 0.0)
    agreement.take(2000, 0.0)
    for _ in range(10):
        agreement.take(0, 0.0)
    assert not agreement.disagrees
