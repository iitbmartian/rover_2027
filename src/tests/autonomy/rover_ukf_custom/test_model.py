"""The motion model against values worked out by hand."""

import numpy as np
import pytest
from rover_ukf_custom.model import (
    N,
    jacobian,
    propagate,
    quaternion_from_rpy,
    rotation,
    rpy_from_quaternion,
    wrap,
)

pytestmark = pytest.mark.unit


def state(**values):
    names = ["x", "y", "z", "roll", "pitch", "yaw", "vx", "vy", "vz", "wr", "wp", "wy"]
    x = np.zeros(N)
    for name, value in values.items():
        x[names.index(name)] = value
    return x


def test_wrap_keeps_angles_in_one_turn():
    assert wrap(3 * np.pi / 2) == pytest.approx(-np.pi / 2)
    assert wrap(-3 * np.pi / 2) == pytest.approx(np.pi / 2)
    assert wrap(0.3) == pytest.approx(0.3)
    assert list(wrap(np.array([2 * np.pi, -2 * np.pi]))) == pytest.approx([0.0, 0.0])


def test_the_rotation_is_a_rotation_and_turns_x_by_yaw():
    r = rotation(0.3, -0.2, 0.9)
    assert r @ r.T == pytest.approx(np.eye(3))
    assert np.linalg.det(r) == pytest.approx(1.0)
    assert rotation(0.0, 0.0, np.pi / 2) @ [1.0, 0.0, 0.0] == pytest.approx([0.0, 1.0, 0.0])


def test_forward_speed_moves_along_the_heading():
    out = propagate(state(vx=2.0, yaw=np.pi / 2), 0.5)
    assert out[:3] == pytest.approx([0.0, 1.0, 0.0])
    assert out[6:] == pytest.approx(state(vx=2.0)[6:])


def test_a_yaw_rate_turns_the_heading_and_a_pitch_rate_the_pitch():
    out = propagate(state(wy=0.4, wp=0.2), 0.5)
    assert out[5] == pytest.approx(0.2)
    assert out[4] == pytest.approx(0.1)


def test_the_planar_jacobian_matches_the_closed_form():
    # x' = x + (vx cos yaw - vy sin yaw) dt, so d x'/d yaw = (-vx sin yaw - vy cos yaw) dt
    x = state(vx=1.5, vy=-0.5, yaw=0.7)
    f = jacobian(x, 0.1)
    assert f[0, 5] == pytest.approx((-1.5 * np.sin(0.7) + 0.5 * np.cos(0.7)) * 0.1, abs=1e-8)
    assert f[0, 6] == pytest.approx(np.cos(0.7) * 0.1, abs=1e-8)
    assert f[0, 7] == pytest.approx(-np.sin(0.7) * 0.1, abs=1e-8)
    assert f[5, 11] == pytest.approx(0.1, abs=1e-8)
    assert np.all(np.diag(f) == pytest.approx(1.0))


def test_the_jacobian_predicts_a_small_change_of_the_state():
    x = state(vx=1.0, vy=0.2, yaw=0.5, roll=0.1, pitch=-0.2, wy=0.3, wr=0.1)
    delta = 1e-4 * np.arange(1, N + 1)
    moved = propagate(x + delta, 0.2) - propagate(x, 0.2)
    assert moved == pytest.approx(jacobian(x, 0.2) @ delta, abs=1e-6)  # second order is left


def test_a_pitch_of_90_degrees_stays_finite():
    out = propagate(state(pitch=np.pi / 2, wy=1.0, wr=1.0), 0.1)
    assert np.all(np.isfinite(out))


@pytest.mark.parametrize("rpy", [(0.0, 0.0, 0.0), (0.3, -0.4, 2.0), (-1.0, 0.5, -3.0)])
def test_the_quaternion_round_trips(rpy):
    assert rpy_from_quaternion(*quaternion_from_rpy(*rpy)) == pytest.approx(rpy)
