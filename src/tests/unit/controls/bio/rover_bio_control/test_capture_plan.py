"""CapturePlan: how many photos, how far apart, and at which pan angles."""

import math

import pytest
from rover_bio_control.panorama_supervisor.capture_plan import CapturePlan

pytestmark = pytest.mark.unit


def test_no_angles_means_no_turn():
    plan = CapturePlan.from_settings(frame_count=3, frame_period=2.0, angles_deg=[])
    assert plan.angles_deg == ()
    assert plan.step_angle(0) is None


def test_angles_are_given_in_degrees_and_turned_in_radians():
    plan = CapturePlan.from_settings(frame_count=2, frame_period=1.0, angles_deg=[0, 90.0])
    assert plan.step_angle(0) == 0.0
    assert plan.step_angle(1) == pytest.approx(math.pi / 2)
    assert isinstance(plan.angles_deg[0], float)


def test_angles_of_the_wrong_length_are_refused():
    with pytest.raises(ValueError, match="angles_deg"):
        CapturePlan.from_settings(frame_count=3, frame_period=1.0, angles_deg=[0.0, 30.0])


def test_fewer_than_two_frames_are_refused():
    with pytest.raises(ValueError, match="frame_count"):
        CapturePlan.from_settings(frame_count=1, frame_period=1.0, angles_deg=[])


def test_a_period_of_zero_is_refused():
    with pytest.raises(ValueError, match="frame_period"):
        CapturePlan.from_settings(frame_count=2, frame_period=0.0, angles_deg=[])
