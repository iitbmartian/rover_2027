"""The cases of the simulator comparison, and when a run of them fails."""

import math

import pytest
from localisation_testing.scenarios import (
    DRIVE,
    MAX_AWAY,
    MIN_PATH,
    SETUPS,
    drive_time,
    problems,
    segment_at,
    table,
)

pytestmark = pytest.mark.unit

GOOD = {"finite": True, "messages": 100, "rms": 0.1, "final": 0.2, "max": 0.3}


def result(**changes):
    base = {"path_length": 20.0, "max_away": 2.0, "filters": {"ekf": GOOD, "ukf": GOOD}}
    return {**base, "gps": GOOD, **changes}


def test_every_sensor_setup_asked_for_is_there():
    assert {(s.imu, s.gps, s.noisy) for s in SETUPS.values()} == {
        (False, False, False),
        (True, False, False),
        (True, True, False),
        (False, False, True),
        (True, False, True),
        (True, True, True),
    }


def test_the_drive_is_long_enough_and_stays_near_the_start():
    """Followed exactly, as commanded."""
    x = y = yaw = length = away = 0.0
    dt = 0.01
    t = 0.0
    while (segment := segment_at(t)) is not None:
        _, vx, vy, wz, _ = segment
        x += dt * (vx * math.cos(yaw) - vy * math.sin(yaw))
        y += dt * (vx * math.sin(yaw) + vy * math.cos(yaw))
        yaw += dt * wz
        length += dt * math.hypot(vx, vy)
        away = max(away, math.hypot(x, y))
        t += dt
    assert t == pytest.approx(drive_time(), abs=0.1)
    assert length > MIN_PATH + 5.0
    assert away < 3.0 < MAX_AWAY
    assert {s[0] for s in DRIVE} == {"ackermann", "crab", "spot"}


def test_a_good_run_has_no_problem():
    assert problems("empty_world", "wheels", result(), {("empty_world", "wheels"): 1.0}) == []


@pytest.mark.parametrize(
    "changes,text",
    [
        ({"path_length": 1.0}, "drove only"),
        ({"max_away": 5.0}, "from the start"),
        ({"filters": {"ekf": GOOD, "ukf": None}}, "ukf gave no"),
        ({"filters": {"ekf": GOOD, "ukf": {"finite": False}}}, "ukf gave a value"),
        ({"filters": {"ekf": {**GOOD, "rms": 2.0}}}, "limit is 1.0"),
    ],
)
def test_what_fails_a_run(changes, text):
    found = problems("empty_world", "wheels", result(**changes), {("empty_world", "wheels"): 1.0})
    assert len(found) == 1 and text in found[0], found


def test_only_the_ekf_is_limited():
    run = result(filters={"ekf": GOOD, "ukf": {**GOOD, "rms": 50.0}})
    assert problems("marsyard", "wheels", run, {("marsyard", "wheels"): 1.0}) == []


def test_a_gps_run_needs_the_gps_odometry():
    found = problems("marsyard", "wheels_imu_gps", result(gps=None), {})
    assert found == ["there was no odometry/gps"]


def test_the_table_names_every_filter_and_the_gps():
    run = result(filters={"ekf": GOOD, "ukf": None, "aekf": {"finite": False, "messages": 3}})
    text = table("marsyard", "wheels_imu_gps", run)
    assert "ukf" in text and "no estimate" in text and "not a number" in text
    assert "(odometry/gps)" in text
