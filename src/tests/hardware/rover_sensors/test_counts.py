"""Raw counts of the wheel boards' sensors, hand checked."""

import math

import pytest
from rover_sensors.counts import counts_to_rad, frame_has_data

pytestmark = pytest.mark.unit


def test_counts_to_rad_wraps_and_offsets():
    assert counts_to_rad(64, 256) == pytest.approx(math.pi / 2)
    assert counts_to_rad(192, 256) == pytest.approx(-math.pi / 2)
    assert counts_to_rad(10, 256, offset_counts=10) == pytest.approx(0.0)


def test_all_zero_data_does_not_count():
    assert not frame_has_data(0, 0, 0, 0)
    assert not frame_has_data(None, None, None, 0)
    assert not frame_has_data()
    assert frame_has_data(0, 0, 0, -1)
    assert frame_has_data(17, 0, 0, 0)
