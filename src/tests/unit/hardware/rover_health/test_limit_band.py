"""A limit band: where it warns, where it errors, and how far back a value must come to clear."""

import math

import pytest
from rover_health.rules.limit_band import BandJudge, LimitBand
from rover_health.rules.verdict import ERROR, OK, WARN

pytestmark = pytest.mark.unit

HOT = LimitBand(warn=45.0, error=60.0, margin=3.0)  # degC, high is bad
LOW = LimitBand(warn=22.5, error=21.5, margin=0.3, low=True)  # V, low is bad


def levels(band, values):
    judge = BandJudge(band)
    return [judge.judge(v) for v in values]


def test_a_value_inside_the_limits_is_ok():
    assert levels(HOT, [20.0, 45.0]) == [OK, OK]  # the limit itself is not a breach


def test_a_value_over_warn_warns_and_over_error_errors():
    assert levels(HOT, [45.1, 60.1]) == [WARN, ERROR]


def test_a_value_jumps_to_error_without_passing_warn_first():
    assert levels(HOT, [30.0, 70.0]) == [OK, ERROR]


def test_a_warning_clears_only_below_the_limit_minus_the_margin():
    assert levels(HOT, [46.0, 44.0, 42.5, 41.9]) == [WARN, WARN, WARN, OK]


def test_an_error_steps_down_to_warn_and_then_to_ok_each_past_its_margin():
    assert levels(HOT, [61.0, 58.0, 56.0, 43.0, 41.0]) == [ERROR, ERROR, WARN, WARN, OK]


def test_a_low_band_mirrors_a_high_one():
    assert levels(LOW, [23.0, 22.4, 21.4, 21.7, 21.9, 22.7, 22.9]) == [
        OK, WARN, ERROR, ERROR, WARN, WARN, OK,
    ]  # fmt: skip


def test_a_band_without_an_error_limit_never_errors():
    band = LimitBand(warn=85.0, margin=5.0)
    assert levels(band, [90.0, 100.0, 79.0]) == [WARN, WARN, OK]


def test_a_value_that_is_not_a_number_is_unknown_and_keeps_the_level():
    judge = BandJudge(HOT)
    assert judge.judge(50.0) == WARN
    assert judge.judge(math.nan) is None
    assert judge.judge(44.0) == WARN


def test_a_band_that_starts_with_a_nan_is_ok_afterwards():
    judge = BandJudge(HOT)
    assert judge.judge(math.nan) is None
    assert judge.judge(20.0) == OK


@pytest.mark.parametrize(
    "arguments",
    [
        {"warn": math.nan},
        {"warn": 45.0, "margin": -1.0},
        {"warn": 45.0, "error": 40.0},  # a high band's error is above its warn
        {"warn": 45.0, "error": math.inf},
        {"warn": 22.5, "error": 23.0, "low": True},  # a low band's error is below its warn
    ],
)
def test_a_band_that_makes_no_sense_is_refused(arguments):
    with pytest.raises(ValueError, match="band"):
        LimitBand(**arguments)


def test_a_band_is_read_from_parameters_by_name():
    values = {"cpu.warn": 70.0, "cpu.error": 80.0, "cpu.margin": 3.0}
    assert LimitBand.read(values.__getitem__, "cpu") == LimitBand(70.0, 80.0, 3.0)


def test_a_band_without_an_error_is_read_without_asking_for_one():
    values = {"humidity.warn": 85.0, "humidity.margin": 5.0}
    band = LimitBand.read(values.__getitem__, "humidity", has_error=False)
    assert band == LimitBand(warn=85.0, margin=5.0)
