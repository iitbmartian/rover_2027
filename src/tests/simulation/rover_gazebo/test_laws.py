"""Hand checked cases of the suspension coupling and PID laws."""

import pytest
from rover_gazebo.explicit_pid import STEER_JOINTS, WHEEL_JOINTS, ExplicitPid, Gains
from rover_gazebo.pid import JointPID, rate_limit
from rover_gazebo.suspension import JOINTS, RockerCoupler

pytestmark = pytest.mark.unit


def test_rate_limit():
    assert rate_limit(0.0, 10.0, 3.0) == 3.0
    assert rate_limit(0.0, -1.0, 3.0) == -1.0


def test_the_coupler_pushes_both_joints_of_a_constraint():
    coupler = RockerCoupler([("BLS_joint", "FLS_joint", -0.5)])
    coupler.rest = [0.0]
    pos = dict.fromkeys(JOINTS, 0.0)
    pos["BLS_joint"] = 0.01  # error 0.01 rad, 80 N m of correction at 8000
    torque = dict(
        zip(
            JOINTS,
            coupler.step(pos, dict.fromkeys(JOINTS, 0.0), 0.0025, 8000.0, 0.0, 400.0, 1.0e6, 0.0),
            strict=True,
        )
    )
    assert torque["BLS_joint"] == pytest.approx(-80.0)
    assert torque["FLS_joint"] == pytest.approx(-40.0)


def test_the_integral_does_not_grow_into_the_limit():
    pid = JointPID()
    for _ in range(1000):
        out = pid.step(10.0, 0.0, 0.005, 5.0, 2.0, 0.0, 10.0, False)
    assert out == 10.0 and pid.integral == 0.0


def test_a_stopped_wheel_drops_its_integral():
    control = ExplicitPid((1, 1, 1, 1), (1, 1, 1, -1))
    vel = dict.fromkeys(WHEEL_JOINTS, 1.0)
    control.wheel_pid["FLD_joint"].integral = 5.0
    out = control.wheels([0.0] * 4, vel, Gains(wheel_max_effort_rate=1.0e9), 0.005)
    # P of -5 N m plus the integral of this one step only
    assert out[0] == pytest.approx(-5.0 + 2.0 * -0.005, abs=1e-6)


def test_steering_torque_follows_the_error():
    control = ExplicitPid((1, 1, 1, 1), (1, 1, 1, -1))
    zero = dict.fromkeys(STEER_JOINTS, 0.0)
    out = control.steer([0.1] * 4, zero, zero, 0.0, Gains(), 0.005)
    assert out == pytest.approx([6.01] * 4)  # 60 x 0.1 from P, 20 x 0.1 x 0.005 from I
