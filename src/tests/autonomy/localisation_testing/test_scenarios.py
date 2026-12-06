"""The cases of the simulator comparison, and when a run of them fails."""

import math

import pytest
from localisation_testing.scenarios import (
    DRIVES,
    SETUPS,
    WORLDS,
    drive_time,
    problems,
    segment_at,
    table,
)

pytestmark = pytest.mark.unit

GOOD = {"finite": True, "messages": 100, "rms": 0.1, "final": 0.2, "max": 0.3}


def result(**changes):
    base = {"path_length": 20.0, "max_away": 2.0, "filters": {"ekf": GOOD, "ukf": GOOD}}
    return {**base, "gps": GOOD | {"origin_offset": 0.01}, **changes}


def test_every_sensor_setup_asked_for_is_there():
    assert {(s.imu, s.gps, s.noisy) for s in SETUPS.values()} == {
        (False, False, False),
        (True, False, False),
        (True, True, False),
        (False, False, True),
        (True, False, True),
        (True, True, True),
    }


def follow(world):
    """(length, furthest from the start, end, seconds) of a drive followed exactly as commanded."""
    x = y = yaw = length = away = t = 0.0
    dt = 0.01
    while (segment := segment_at(world, t)) is not None:
        _, vx, vy, wz, _ = segment
        x += dt * (vx * math.cos(yaw) - vy * math.sin(yaw))
        y += dt * (vx * math.sin(yaw) + vy * math.cos(yaw))
        yaw += dt * wz
        length += dt * math.hypot(vx, vy)
        away = max(away, math.hypot(x, y))
        t += dt
    return length, away, math.hypot(x, y), t


def test_every_world_has_a_drive():
    assert set(DRIVES) == {*WORLDS, "mars_1"}
    assert set(WORLDS) == {"empty_world", "flat", "marsyard", "ledge", "bars"}


@pytest.mark.parametrize("world", WORLDS)
def test_a_drive_is_long_enough_and_stays_on_its_ground(world):
    length, away, end, t = follow(world)
    assert t == pytest.approx(drive_time(world), abs=0.1)
    assert length > DRIVES[world].min_path + 5.0
    assert away < DRIVES[world].max_away - 0.5
    assert end < 1.0


@pytest.mark.parametrize("world", ["empty_world", "flat", "marsyard"])
def test_the_loops_use_every_steer_mode_within_three_metres(world):
    assert follow(world)[1] < 3.0
    assert {s[0] for s in DRIVES[world].segments} == {"ackermann", "crab", "spot"}


@pytest.mark.parametrize("world", ["ledge", "bars"])
def test_the_obstacle_drive_goes_straight_past_the_obstacles(world):
    length, away, _, _ = follow(world)
    assert away == pytest.approx(4.0, abs=0.05)  # the bars end 2.75 m ahead of the spawn point
    assert all(s[2] == s[3] == 0.0 for s in DRIVES[world].segments)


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
