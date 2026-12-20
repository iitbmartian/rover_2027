"""CaptureSteps: turn, wait, take the newest frame that arrived after the wait began."""

import pytest
from rover_bio_control.panorama_supervisor.capture_plan import CapturePlan
from rover_bio_control.panorama_supervisor.capture_steps import CaptureSteps

pytestmark = pytest.mark.unit

TIMEOUT = 1.0  # s, camera_timeout


def steps(count=2, period=2.0, angles=()):
    plan = CapturePlan.from_settings(frame_count=count, frame_period=period, angles_deg=angles)
    return CaptureSteps(plan, camera_timeout=TIMEOUT)


def test_without_angles_nothing_turns_and_one_frame_is_kept_per_period():
    capture = steps()
    capture.start(0.0)
    assert capture.tick(0.0) is None
    capture.on_frame(b"a", 1.0)
    capture.on_frame(b"b", 1.5)
    assert capture.tick(1.9) is None  # still waiting
    assert capture.tick(2.0) is None
    assert capture.frames == (b"b",) and capture.frames_taken == 1
    capture.on_frame(b"c", 3.0)
    capture.tick(4.0)
    assert capture.frames == (b"b", b"c") and capture.is_done
    assert capture.failed_message == ""


def test_each_step_starts_with_a_turn_when_angles_exist():
    capture = steps(angles=(0.0, 180.0))
    capture.start(0.0)
    assert capture.tick(0.0) == pytest.approx(0.0)
    capture.on_frame(b"a", 1.0)
    assert capture.tick(2.0) == pytest.approx(3.141592653589793)  # frame kept, next step turns


def test_a_frame_older_than_the_wait_is_ignored():
    capture = steps()
    capture.on_frame(b"old", 0.0)
    capture.start(0.5)
    capture.tick(0.5)
    capture.tick(2.5)
    assert capture.frames_taken == 0
    capture.on_frame(b"new", 2.7)
    capture.tick(2.8)
    assert capture.frames == (b"new",)


def test_a_silent_camera_fails_the_capture():
    capture = steps()
    capture.start(0.0)
    capture.tick(0.0)
    capture.tick(2.9)
    assert not capture.is_done and capture.failed_message == ""
    capture.tick(3.0)
    assert capture.failed_message == "no camera frame"
    assert capture.is_done


def test_a_cancel_stops_mid_way():
    capture = steps(count=3)
    capture.start(0.0)
    capture.tick(0.0)
    capture.on_frame(b"a", 1.0)
    capture.tick(2.0)
    capture.cancel()
    assert capture.is_done and capture.frames_taken == 1
    capture.on_frame(b"b", 3.0)
    assert capture.tick(5.0) is None and capture.frames_taken == 1
