"""The safety filter: heat, roll-away, measured current, traction and its reports."""

import math
import random

import pytest
from dynamic_cases import GUARD, MOTOR, replaced
from rover_drive_control.dynamic.safety.cbf_filter import CbfFilter
from rover_drive_control.dynamic.safety.motor_heat import HeatBarrier

pytestmark = pytest.mark.unit
J = "fl_drive"


def guard(**changes):
    return CbfFilter({J: MOTOR}, {J: replaced(GUARD, **changes)})


def step(f, u=0.3, w=5.0, move=True, s=1, tgt=5.0, n=1, meas=None, ground=None):
    out = None
    for _ in range(n):
        if meas is not None:
            f.set_measured({J: meas})
        if ground is not None:
            f.set_ground({J: ground})
        out = f.update(0.01, {J: u}, {J: w}, {J: move}, {J: s}, {J: tgt})
        u = f.post(J, u) if move else u
    return out


def test_motor_current_and_duty_window():
    assert MOTOR.current(1.0, 0.0) == 48.0  # stall: the whole bus across R
    w = 24.0 / (0.03 * 50.0)  # no load speed
    assert abs(MOTOR.current(1.0, w)) < 1e-9
    lo, hi = MOTOR.duty_window(10.0, 0.0)
    assert abs(hi - 10.0 * 0.5 / 24.0) < 1e-12 and abs(lo + hi) < 1e-12
    lo, hi = MOTOR.duty_window(10.0, w)  # the window moves with the back-EMF
    assert abs(MOTOR.current(hi, w) - 10.0) < 1e-9 and lo <= 0.0 <= hi


def test_the_heat_limit_is_the_peak_cold_and_the_rating_at_budget():
    assert abs(HeatBarrier.limit(GUARD, 0.0) - GUARD.i_peak) < 1e-9
    assert abs(HeatBarrier.limit(GUARD, 1.0) - GUARD.i_cont) < 1e-9
    assert HeatBarrier.limit(GUARD, 1.05) < GUARD.i_cont  # over budget: it cools
    limits = [HeatBarrier.limit(GUARD, h / 10) for h in range(11)]
    assert all(a > b for a, b in zip(limits, limits[1:], strict=False))


def test_the_window_holds_zero_and_a_parked_joint_is_free():
    f = guard()
    assert f.update(0.01, {J: 0.0}, {J: 0.0}, {J: False}, {}, {})[J] == (-1.0, 1.0)
    for _ in range(50):
        w = f.update(0.01, {J: 0.5}, {J: 3.0}, {J: True}, {J: 1}, {J: 3.0})
    lo, hi = w[J]
    assert lo <= 0.0 <= hi < 1.0


def test_roll_away_beats_the_heat_window_and_is_reported_then_cleared():
    f = guard()
    f.j[J].heat = 1.1  # a hot motor: a narrow heat window
    u = 0.3
    for _ in range(60):  # asked forward, rolling back at 2 rad/s
        f.update(0.01, {J: u}, {J: -2.0}, {J: True}, {J: 1}, {J: 2.0})
        g = f.j[J]
        u = f.post(J, min(0.3, g.hi))
    assert u > g.hi
    assert f.overloaded() == [J] and g.state == "overload"
    f.update(0.01, {J: u}, {J: 0.0}, {J: False}, {}, {})
    assert f.overloaded() == []


def test_rolling_back_against_the_command_gets_a_forward_push_whatever_the_pid_asks():
    f = guard()
    for _ in range(100):  # rolling backwards fast, asked forward
        f.update(0.01, {J: 0.5}, {J: -3.0}, {J: True}, {J: 1}, {J: 1.0})
    g = f.j[J]
    assert g.u_r > 0.0 and f.post(J, 0.0) >= g.u_r


def test_heat_follows_the_sensor_and_falls_back_to_the_model_when_stale():
    f = guard()
    u0 = 0.03 * 50 * 5.0 / 24.0  # the model reads about 0 A
    step(f, u=u0, w=5.0, n=1000, meas=20.0)
    g = f.j[J]
    assert g.src == "sensor" and abs(g.i_meas_f - 20.0) < 0.5 and g.heat > 0.5
    heat = g.heat
    step(f, u=u0, w=5.0, n=1000)
    assert g.src == "model" and g.heat < heat


def test_sensor_noise_is_filtered_before_it_heats():
    rng = random.Random(1)
    f = guard()
    for _ in range(3000):  # 0 A with 1 A of noise for 30 s
        step(f, u=0.0, w=0.0, move=False, meas=rng.gauss(0.0, 1.0))
    assert f.j[J].heat < 0.003


def test_a_sensor_and_model_mismatch_is_reported_and_the_ratio_learnt():
    f = guard()
    u, w = 0.5, 5.0
    est = (u * 24.0 - 0.03 * 50 * w) / 0.5
    step(f, u=u, w=w, n=800, meas=2.0 * est)
    g = f.j[J]
    assert g.mismatch and any("sensor" in e[4] for e in f.pop_events())
    assert 1.5 < g.k <= 2.0
    model_only = guard(use_measured=False)
    model_only.j[J].heat = g.heat
    assert g.hi < step(model_only, u=u, w=w)[J][1]


def test_traction_is_idle_while_gripping_and_cuts_a_spinning_wheel():
    f = guard()
    step(f, u=0.3, w=5.0, n=200, ground=5.0)
    g = f.j[J]
    steady = (5.0 * 5.0 - g.d_hat) / 80.0
    assert g.u_t is not None and g.u_t > steady + 0.2 and not g.trac_bind
    f = guard()
    step(f, u=0.3, w=5.0, n=50, ground=5.0)
    out = step(f, u=0.9, w=15.0, n=100, ground=5.0)  # three times the ground speed
    g = f.j[J]
    assert g.u_t == 0.0 and out[J][1] == 0.0 and g.trac_bind


def test_sliding_back_against_the_command_is_reported():
    f = guard()
    g = f.j[J]
    for _ in range(300):
        f.set_ground({J: -1.0})
        f.update(0.01, {J: 0.4}, {J: 2.0}, {J: True}, {J: 1}, {J: 3.0})
        u = f.post(J, min(0.4, g.hi))
    assert g.trac_bind and u < 0.4
    assert g.slip_hold and any("slipping, cannot hold" in e[4] for e in f.pop_events())


def test_a_parked_hold_above_the_rating_with_little_budget_left_is_flagged():
    f = guard(heat_hold=0.5, t_hold=0.2)
    f.j[J].heat = 0.6
    for _ in range(50):
        f.update(0.01, {J: 0.6}, {J: 0.0}, {J: False}, {}, {})
    assert f.hot_holds() == [J]
    f.update(0.01, {J: 0.6}, {J: 0.0}, {J: True}, {J: 1}, {J: 2.0})
    assert f.hot_holds() == []  # moving again


def test_a_reset_keeps_the_heat():
    f = guard()
    f.j[J].heat = 0.7
    f.reset()
    assert f.j[J].heat == 0.7 and f.j[J].state == "ok"


@pytest.mark.parametrize("speed", [math.nan, math.inf])
def test_a_joint_without_a_usable_speed_gets_no_window(speed):
    assert J not in guard().update(0.01, {J: 0.3}, {J: speed}, {J: True}, {J: 1}, {J: 1.0})
