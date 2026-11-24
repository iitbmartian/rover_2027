"""Suspension torque helpers. Joint order FLS, BLS, BRS, FRS."""

import math

import pytest
from rover_gazebo.suspension import RockerCoupler, RockerHolder

pytestmark = pytest.mark.unit

ORDER = ["FLS_joint", "BLS_joint", "BRS_joint", "FRS_joint"]
CONSTRAINTS = [
    ("BLS_joint", "FLS_joint", -0.577165),
    ("BRS_joint", "FRS_joint", -0.572734),
    ("BLS_joint", "BRS_joint", -1.0),
]
DT = 1.0 / 400.0


def coupler(**kw):
    args = dict(
        order=ORDER,
        constraints=CONSTRAINTS,
        rest=[0.0, 0.0, 0.0],
        stiffness=8000.0,
        damping=1000.0,
        max_torque=400.0,
        max_torque_rate=1.0e6,
        filter_tau=0.0,
        dt=DT,
    )
    args.update(kw)
    return RockerCoupler(**args)


def state(**values):
    pos = {j: 0.0 for j in ORDER}
    pos.update(values)
    return pos


def test_no_torque_at_rest():
    tau = coupler().step(state(), state())
    assert [tau[j] for j in ORDER] == [0.0] * 4


def test_front_left_raised_pushes_back_on_the_left_pair():
    # e = 0 - (-0.577165 * 0.05) = 0.0288583, g = 8000 * e = 230.866
    tau = coupler().step(state(FLS_joint=0.05), state())
    assert tau["BLS_joint"] == pytest.approx(-230.866, abs=0.01)
    assert tau["FLS_joint"] == pytest.approx(-133.248, abs=0.01)
    assert tau["BRS_joint"] == pytest.approx(0.0)


def test_each_torque_is_limited():
    tau = coupler().step(state(FLS_joint=0.5), state())
    assert max(abs(v) for v in tau.values()) <= 400.0


def test_torque_rate_limit_slews_from_the_previous_value():
    c = coupler(max_torque_rate=1000.0)  # 1000 N m/s * 1/400 s = 2.5 N m per step
    tau = c.step(state(FLS_joint=0.05), state())
    assert abs(tau["BLS_joint"]) == pytest.approx(2.5)


def test_velocity_filter_smooths_a_step_in_velocity():
    c = coupler(filter_tau=0.05)
    c.step(state(), state())  # the filter starts at the first sample, so smoothing shows from here
    filtered = c.step(state(), state(FLS_joint=1.0))
    plain = coupler().step(state(), state(FLS_joint=1.0))
    assert abs(filtered["FLS_joint"]) < abs(plain["FLS_joint"])


@pytest.mark.parametrize("bad", [float("nan"), float("inf")])
def test_non_finite_joint_sample_is_ignored_and_torque_does_not_jump(bad):
    c = coupler()
    c.step(state(), state())
    tau = c.step(state(FLS_joint=bad), state())
    assert all(math.isfinite(v) and abs(v) < 1.0 for v in tau.values())


def holder(**kw):
    args = dict(
        rest=0.0,
        stiffness=8000.0,
        damping=1000.0,
        max_torque=2000.0,
        max_torque_rate=1.0e6,
        filter_tau=0.0,
        dt=DT,
    )
    args.update(kw)
    return RockerHolder(**args)


def test_hold_torque_is_minus_stiffness_times_displacement():
    assert holder().step(0.1, 0.0) == pytest.approx(-800.0)


def test_hold_torque_includes_damping_on_velocity():
    assert holder().step(0.0, 0.4) == pytest.approx(-400.0)


def test_hold_torque_is_limited():
    assert holder().step(3.0, 0.0) == pytest.approx(-2000.0)


@pytest.mark.parametrize("bad", [float("nan"), float("inf")])
def test_hold_ignores_a_non_finite_sample(bad):
    h = holder()
    h.step(0.0, 0.0)
    assert abs(h.step(bad, 0.0)) < 1.0
