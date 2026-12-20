"""MotorCalibration and AgreementCheck: raw board counts to calibrated values, and whether the two
angle sensors of the steering move together."""

import pytest
from rover_joints.calibration.harmonic_correction import HarmonicCorrection
from rover_joints.calibration.wheel_calibration import MotorCalibration
from rover_joints.wheels.steering.agreement_check import AgreementCheck, AgreementSettings

pytestmark = pytest.mark.unit


def test_the_default_calibration_changes_nothing():
    plain = MotorCalibration()
    assert plain.magnet(100) == 100 and plain.count(65530) == 65530
    assert plain.rate(0.5) == 0.5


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


def check(limit=100.0, hold=3, drop=4):
    settings = AgreementSettings(limit=limit, hold=hold, drop=drop, quad_counts_per_turn=16128)
    return AgreementCheck(settings)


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


def test_a_dead_count_is_found_again_and_again():
    agreement = check(drop=4)
    found = []
    for step in range(60):
        agreement.take(10 * step, 0.0)
        found.append(agreement.disagrees)
    starts = [i for i in range(1, 60) if found[i] and not found[i - 1]]
    assert starts == [13, 30, 47]  # 110 counts apart at step 11, the third in a row at 13
    assert found[13:18] == [True] * 4 + [False]


def test_sensors_that_agree_again_after_a_jump_stay_in_agreement():
    agreement = check(drop=4)
    agreement.take(0, 0.0)
    found = []
    for _ in range(50):
        agreement.take(500, 0.0)  # the encoder missed a move, then both stand still
        found.append(agreement.disagrees)
    assert found == [False] * 2 + [True] * 4 + [False] * 44


def test_one_bad_sample_is_not_a_disagreement():
    agreement = check()
    agreement.take(0, 0.0)
    agreement.take(2000, 0.0)
    for _ in range(10):
        agreement.take(0, 0.0)
    assert not agreement.disagrees
