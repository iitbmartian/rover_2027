"""Eight independent joint loops for explicit_pid mode. Order FL, FR, BL, BR."""

import math

import pytest
from rover_gazebo.explicit_pid import ExplicitPidController, PidGains

pytestmark = pytest.mark.unit

DT = 0.005
SIGNS_STEER = [-1.0] * 4
SIGNS_DRIVE = [1.0, 1.0, 1.0, -1.0]
Z = [0.0] * 4


def controller(**gains):
    return ExplicitPidController(SIGNS_STEER, SIGNS_DRIVE, PidGains(**gains), DT)


def test_no_effort_when_on_target():
    steer, wheel = controller().step(Z, Z, Z, Z, Z, 0.0)
    assert steer == Z and wheel == Z


def test_steering_error_gives_kp_error_plus_integral_term():
    steer, _ = controller().step([0.2] * 4, Z, Z, Z, Z, 0.0)
    assert steer == pytest.approx([12.02] * 4)


def test_wheel_effort_is_slew_limited_on_the_first_step():
    # kp 5 with error 1 asks 5.01 N m, the 1000 N m/s limit allows 5.0 in 0.005 s
    _, wheel = controller().step(Z, [1.0] * 4, Z, Z, Z, 0.0)
    assert wheel == pytest.approx([5.0] * 4)


def test_stopped_wheel_target_clears_the_integral():
    c = controller()
    for _ in range(50):
        c.step(Z, [1.0] * 4, Z, Z, Z, 0.0)
    for _ in range(3):
        _, wheel = c.step(Z, Z, Z, Z, [0.5] * 4, 0.0)
    assert wheel[0] < 0.0  # only P on the 0.5 rad/s excess, no stored integral


def test_chassis_yaw_rate_is_ignored_at_default_gains():
    a, _ = controller().step([0.1] * 4, Z, Z, Z, Z, 0.7)
    b, _ = controller().step([0.1] * 4, Z, Z, Z, Z, 0.0)
    assert a == pytest.approx(b)


def test_nan_yaw_rate_is_ignored():
    steer, wheel = controller().step(Z, Z, Z, Z, Z, float("nan"))
    assert steer == Z and wheel == Z


@pytest.mark.parametrize("where", ["steer_pos", "steer_vel", "wheel_vel"])
def test_non_finite_joint_state_gives_no_large_effort(where):
    pos, svel, wvel = list(Z), list(Z), list(Z)
    {"steer_pos": pos, "steer_vel": svel, "wheel_vel": wvel}[where][0] = float("nan")
    steer, wheel = controller().step(Z, Z, pos, svel, wvel, 0.0)
    assert all(math.isfinite(v) and abs(v) < 1.0 for v in steer + wheel)
