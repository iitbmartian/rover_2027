"""The errors against paths worked out by hand."""

import math

import numpy as np
import pytest
from localisation_testing.metrics import errors, offset_errors, relative, travelled

pytestmark = pytest.mark.unit


def straight(offset=(0.0, 0.0), yaw=0.0, speed=1.0, n=101):
    """Along the heading `yaw` from `offset`, 10 s."""
    t = np.linspace(0.0, 10.0, n)
    return np.column_stack(
        (
            t,
            offset[0] + speed * t * math.cos(yaw),
            offset[1] + speed * t * math.sin(yaw),
            np.full(n, yaw),
        )
    )


def test_a_path_is_seen_from_its_own_pose_at_the_start():
    path = relative(straight(offset=(3.0, 4.0), yaw=math.pi / 2), 2.0)
    assert path[0] == pytest.approx([2.0, 0.0, 0.0, 0.0], abs=1e-9)
    assert path[-1] == pytest.approx([10.0, 8.0, 0.0, 0.0], abs=1e-9)


def test_the_same_motion_in_another_frame_has_no_error():
    result = errors(straight(offset=(5.0, -2.0), yaw=2.5), straight(), 1.0)
    assert result["rms"] == pytest.approx(0.0, abs=1e-9)
    assert result["yaw_rms_deg"] == pytest.approx(0.0, abs=1e-9)


def test_a_speed_read_ten_percent_high():
    result = errors(straight(speed=1.1, n=51), straight(), 0.0)
    assert result["final"] == pytest.approx(1.0)
    assert result["max"] == pytest.approx(1.0)
    assert result["percent_of_path"] == pytest.approx(10.0)
    assert result["messages"] == 51


def test_a_heading_that_wraps_is_not_an_error():
    t = np.linspace(0.0, 10.0, 101)
    turning = np.column_stack((t, np.zeros(101), np.zeros(101), np.angle(np.exp(1j * t))))
    assert errors(turning[::3], turning, 0.0)["yaw_rms_deg"] == pytest.approx(0.0, abs=0.01)


def test_too_few_or_broken_estimates_are_not_scored():
    assert errors(straight(n=5), straight(), 0.0) is None
    assert errors([], straight(), 0.0) is None
    broken = straight()
    broken[50, 1] = np.nan
    assert errors(broken, straight(), 0.0) == {"finite": False, "messages": 101}


def test_a_position_source_is_aligned_by_its_mean_offset_while_standing():
    truth = straight()
    truth[truth[:, 0] < 5.0, 1] = 0.0  # stands for 5 s, then moves
    truth[truth[:, 0] >= 5.0, 1] -= 5.0
    noise = np.where(np.arange(101) % 2, 0.1, -0.1)
    fixes = np.column_stack((truth[:, 0], truth[:, 1] + 2.0 + noise, truth[:, 2]))
    fixes[truth[:, 0] < 5.0, 1] = 2.0
    result = offset_errors(fixes, truth, 5.0, 5.0)
    assert result["rms"] == pytest.approx(0.1)


def test_a_position_source_is_compared_in_the_frame_the_rover_started_in():
    # the rover faces north in the world, its odom frame has x along that heading
    truth = straight(offset=(3.0, 4.0), yaw=math.pi / 2)
    truth[truth[:, 0] < 5.0, 1:3] = (3.0, 4.0)
    truth[truth[:, 0] >= 5.0, 2] -= 5.0
    along = truth[:, 2] - 4.0
    fixes = np.column_stack((truth[:, 0], along, np.zeros(101)))
    assert offset_errors(fixes, truth, 5.0, 5.0)["max"] == pytest.approx(0.0, abs=1e-9)


def test_length_and_reach_of_a_path():
    out_and_back = [(0, 0, 0, 0), (1, 3, 4, 0), (2, 0, 0, 0)]
    assert travelled(out_and_back) == (10.0, 5.0)
