"""DutyShaper: an effort to a duty, and when the duty turns on and off."""

import math

import pytest
from rover_drive_control.command.duty_shaper import DutyShaper

pytestmark = pytest.mark.unit


def test_a_deadband_lifts_the_smallest_effort_and_keeps_full_range():
    assert DutyShaper.shape(0.5, deadband=0.2) == pytest.approx(0.6)
    assert DutyShaper.shape(1.0, deadband=0.2, max_duty=0.8) == pytest.approx(0.8)
    assert DutyShaper.shape(math.nan, deadband=0.2) == 0.0


def test_the_gate_holds_between_stop_and_start():
    assert DutyShaper.held(0.05, False, 0.1, 1.0, 0.1, 0.02) == (0.0, False)
    duty, on = DutyShaper.held(0.05, True, 0.1, 1.0, 0.1, 0.02)
    assert on and duty > 0.1
