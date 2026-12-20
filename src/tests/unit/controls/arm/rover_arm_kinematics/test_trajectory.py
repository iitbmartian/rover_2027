"""Trajectories: rest to rest, inside the speed and acceleration limits, through every waypoint."""

import numpy as np
import pytest
from rover_arm_kinematics.path.trajectory import PathLimits, Trajectory

pytestmark = pytest.mark.unit

LIMITS = PathLimits((0.26, 0.52), (0.52, 1.05))
STEP = 0.002  # s


def sampled(trajectory):
    """(angles, speeds) at every STEP, as arrays."""
    times = np.arange(0.0, trajectory.duration + STEP, STEP)
    found = [trajectory.sample(t) for t in times]
    return np.array([a for a, _ in found]), np.array([s for _, s in found])


def curve():
    """A path that bends: the shoulder goes there and back while the elbow goes on."""
    u = np.linspace(0.0, 1.0, 200)
    return np.column_stack([0.4 * np.sin(np.pi * u), 1.2 * u])


@pytest.mark.parametrize("path", (np.linspace([0.0, 0.5], [0.8, -0.4], 101), curve()))
def test_a_move_begins_and_ends_at_rest_inside_the_limits(path):
    trajectory = Trajectory(path, LIMITS)
    angles, speeds = sampled(trajectory)
    assert angles[0] == pytest.approx(path[0]) and angles[-1] == pytest.approx(path[-1])
    assert speeds[0] == pytest.approx([0.0, 0.0]) and speeds[-1] == pytest.approx([0.0, 0.0])
    assert np.all(np.abs(speeds) <= np.array(LIMITS.speeds) * 1.02)
    gains = np.abs(np.diff(speeds, axis=0)) / STEP
    assert np.all(np.percentile(gains, 99, axis=0) <= np.array(LIMITS.accelerations) * 1.1)


def test_the_speeds_are_the_change_of_the_angles():
    angles, speeds = sampled(Trajectory(curve(), LIMITS))
    measured = np.gradient(angles, STEP, axis=0)
    assert np.max(np.abs(measured - speeds)[2:-2]) < 0.01


def test_a_long_move_reaches_its_speed_limit():
    trajectory = Trajectory.between((0.0,), (1.0,), PathLimits((0.1,), (0.3,)))
    _, speeds = sampled(trajectory)
    assert np.max(speeds) == pytest.approx(0.1, rel=1e-3)
    assert 10.0 < trajectory.duration < 11.0


def test_the_tool_distance_has_limits_of_its_own():
    path = np.linspace([0.0, 0.0], [0.1, 0.1], 101)
    limits = PathLimits((*LIMITS.speeds, 0.05), (*LIMITS.accelerations, 0.2))
    trajectory = Trajectory(path, limits, np.linspace(0.0, 0.5, 101))
    assert trajectory.duration >= 10.0


def test_a_move_to_the_same_place_takes_no_time():
    trajectory = Trajectory.between((0.3, 0.4), (0.3, 0.4), LIMITS)
    assert trajectory.duration == 0.0
    assert trajectory.sample(0.0) == ([0.3, 0.4], [0.0, 0.0])


def test_a_time_outside_the_move_gives_its_ends():
    trajectory = Trajectory.between((0.0,), (0.5,), PathLimits((0.1,), (0.3,)))
    assert trajectory.sample(-1.0)[0] == pytest.approx([0.0])
    assert trajectory.sample(99.0) == ([0.5], [0.0])
