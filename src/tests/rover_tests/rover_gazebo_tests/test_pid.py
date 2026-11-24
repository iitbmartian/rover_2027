"""JointPID: one joint, error and measured rate in, effort out."""

import math

import pytest
from rover_gazebo.pid import JointPID

pytestmark = pytest.mark.unit

DT = 0.005


def test_steering_first_step_is_kp_error_plus_ki_error_dt():
    # kp 60, ki 20, error 0.2: 12 + 20 * (0.2 * 0.005) = 12.02
    out = JointPID().step(0.2, 0.0, DT, 60.0, 20.0, 2.0, 60.0, True)
    assert out == pytest.approx(12.02)


def test_wheel_first_step():
    # kp 5, ki 2, error 1: 5 + 2 * (1 * 0.005) = 5.01
    assert JointPID().step(1.0, 0.0, DT, 5.0, 2.0, 0.0, 60.0, False) == pytest.approx(5.01)


def test_derivative_on_measurement_opposes_the_measured_rate():
    # zero error, rate 2, kd 2: output is -kd * rate = -4
    assert JointPID().step(0.0, 2.0, DT, 60.0, 20.0, 2.0, 60.0, True) == pytest.approx(-4.0)


def test_output_is_clamped_to_the_limit():
    assert JointPID().step(100.0, 0.0, DT, 5.0, 2.0, 0.0, 60.0, False) == 60.0
    assert JointPID().step(-100.0, 0.0, DT, 5.0, 2.0, 0.0, 60.0, False) == -60.0


def test_integrator_does_not_wind_up_under_saturation():
    pid = JointPID()
    for _ in range(2000):  # 10 s of a huge error with the output pinned
        out = pid.step(100.0, 0.0, DT, 5.0, 2.0, 0.0, 60.0, False)
    assert out == 60.0
    assert pid.step(-1.0, 0.0, DT, 5.0, 2.0, 0.0, 60.0, False) < 0.0


def test_reset_clears_state():
    pid = JointPID()
    for _ in range(100):
        pid.step(1.0, 0.0, DT, 5.0, 2.0, 0.0, 60.0, False)
    pid.reset()
    assert pid.step(1.0, 0.0, DT, 5.0, 2.0, 0.0, 60.0, False) == pytest.approx(5.01)


def test_zero_dt_does_not_crash():
    out = JointPID().step(1.0, 0.0, 0.0, 5.0, 2.0, 2.0, 60.0, False)
    assert math.isfinite(out)


@pytest.mark.parametrize(
    "error,rate",
    [(float("nan"), 0.0), (0.0, float("nan")), (float("inf"), 0.0), (0.0, float("-inf"))],
)
def test_non_finite_input_gives_zero_effort_and_keeps_state(error, rate):
    pid = JointPID()
    pid.step(1.0, 0.0, DT, 5.0, 2.0, 0.0, 60.0, True)
    integral = pid.integral
    assert pid.step(error, rate, DT, 5.0, 2.0, 2.0, 60.0, True) == 0.0
    assert pid.integral == integral

# throwaway
