"""The dynamic mode's load parts: slope estimate, slope term, parked calibration, observer."""

import math
import random

import numpy as np
import pytest
from dynamic_cases import CALIBRATOR, ESTIMATOR, OBSERVER, STATIONS, TERM, replaced
from rover_drive_control.dynamic.load.disturbance_observer import (
    DisturbanceObserver,
    ObserverModel,
)
from rover_drive_control.dynamic.load.slope_calibrator import SlopeCalibrator
from rover_drive_control.dynamic.load.slope_estimator import SlopeEstimator
from rover_drive_control.dynamic.load.slope_term import SlopeTerm
from rover_drive_control.dynamic.load.vector3 import G
from rover_drive_control.pid.pid import Pid
from rover_drive_control.pid.pid_gains import PidGains

pytestmark = pytest.mark.unit
WHEELS = list(STATIONS)


def imu(pitch, a_fwd=0.0):
    """(gyro, specific force) of a rover at rest or speeding up, pitch positive nose down."""
    g = (G * math.sin(pitch), 0.0, -G * math.cos(pitch))
    return (0.0, 0.0, 0.0), (a_fwd - g[0], -g[1], -g[2])


def test_the_estimate_settles_on_a_static_slope():
    est = SlopeEstimator(ESTIMATOR)
    pitch = -math.radians(15)  # nose up
    for _ in range(1000):
        est.update(0.01, *imu(pitch), v_body=(0.0, 0.0))
    assert abs(est.pitch_roll()[0] - pitch) < 1e-3


def test_speeding_up_on_flat_ground_is_not_a_slope():
    est = SlopeEstimator(ESTIMATOR)
    for _ in range(50):
        est.update(0.01, *imu(0.0), v_body=(0.0, 0.0))
    v, worst = 0.0, 0.0
    for _ in range(300):  # 3 s of 1.5 m/s^2, a hard start; a plain tilt reads sin 0.15
        v += 1.5 * 0.01
        est.update(0.01, *imu(0.0, 1.5), v_body=(v, 0.0))
        worst = max(worst, abs(est.g[0]) / G)
    assert worst < 0.02


def test_slip_stops_the_correction():
    est = SlopeEstimator(ESTIMATOR)
    for _ in range(100):
        est.update(0.01, *imu(0.0), v_body=(0.0, 0.0))
    for _ in range(200):
        est.update(0.01, (0, 0, 0), (3.0, 0, G), v_body=(0.0, 0.0), slipping=True)
    assert est.trust == 0.0 and abs(est.g[0]) < 0.05


def test_a_bad_start_heals_while_parked_even_with_slip_flagged():
    est = SlopeEstimator(ESTIMATOR)
    est.update(0.01, (0.0, 0.0, 0.0), (2.0, 0.0, 9.6), v_body=(0.0, 0.0))  # knocked at start
    assert abs(math.degrees(est.pitch_roll()[0])) > 8.0
    rnd = random.Random(3)
    for _ in range(1500):  # 15 s parked on the level, 1 m/s^2 of jitter
        f = tuple(x + rnd.gauss(0.0, 1.0) for x in (0.0, 0.0, G))
        est.update(0.01, (0.0, 0.0, 0.0), f, v_body=(0.0, 0.0), slipping=True)
    assert abs(math.degrees(est.pitch_roll()[0])) < 1.5
    moving = SlopeEstimator(ESTIMATOR)
    moving.update(0.01, (0.0, 0.0, 0.0), (2.0, 0.0, 9.6), v_body=(0.0, 0.0))
    p0 = moving.pitch_roll()[0]
    for _ in range(200):  # moving and slipping: the wheels say nothing about the body
        moving.update(0.01, (0.0, 0.0, 0.0), (0.0, 0.0, G), v_body=(0.5, 0.0), slipping=True)
    assert moving.pitch_roll()[0] == p0


@pytest.mark.parametrize("bad", [(math.nan, 0.0, G), (0.0, math.inf, G)])
def test_a_sample_that_is_not_finite_is_ignored(bad):
    est = SlopeEstimator(ESTIMATOR)
    est.update(0.01, *imu(0.0), v_body=(0.0, 0.0))
    before = est.g
    est.update(0.01, (0.0, 0.0, 0.0), bad, v_body=(0.0, 0.0))
    assert est.g == before


def test_the_estimate_never_starts_on_the_move():
    est = SlopeEstimator(ESTIMATOR)
    est.update(0.01, *imu(0.0, 2.0), v_body=(0.5, 0.0))
    assert not est.ready


def test_the_slope_term_pushes_uphill_along_each_wheel():
    term = SlopeTerm(STATIONS, replaced(TERM, k_slope=0.3, rate_limit=0.0, deadband=0.0))
    g_up = (G * math.sin(-0.2), 0.0, -G * math.cos(0.2))  # nose up
    u = term.compute(g_up, dict.fromkeys(WHEELS, 0.0), 0.01)
    assert all(abs(x - 0.3 * math.sin(0.2)) < 1e-9 for x in u.values())
    u = term.compute(g_up, dict.fromkeys(WHEELS, math.pi / 2), 0.01)  # crabbing sideways
    assert all(abs(x) < 1e-9 for x in u.values())
    u = term.compute(g_up, dict.fromkeys(WHEELS, math.pi), 0.01)  # wheels turned backwards
    assert all(x < 0 for x in u.values())


def test_the_slope_term_is_off_clamped_rate_limited_and_shared():
    steer = dict.fromkeys(WHEELS, 0.0)
    g_up = (G * math.sin(-0.5), 0.0, -G * math.cos(0.5))
    assert all(v == 0.0 for v in SlopeTerm(STATIONS, TERM).compute(g_up, steer, 0.01).values())
    term = SlopeTerm(STATIONS, replaced(TERM, k_slope=2.0))
    assert max(term.compute(g_up, steer, 0.01).values()) <= 0.01 + 1e-12
    for _ in range(100):
        u = term.compute(g_up, steer, 0.01)
    assert max(u.values()) == 0.3
    share = SlopeTerm(STATIONS, replaced(TERM, k_slope=0.3, cg_height=0.5)).shares(g_up)
    assert share["bl"] > 1.0 > share["fl"] and abs(sum(share.values()) - 4.0) < 1e-9


def test_without_gravity_the_slope_term_ramps_to_zero():
    term = SlopeTerm(STATIONS, replaced(TERM, k_slope=1.0))
    g_up = (G * math.sin(-0.3), 0.0, -G * math.cos(0.3))
    for _ in range(100):
        term.compute(g_up, dict.fromkeys(WHEELS, 0.0), 0.01)
    u = term.compute(None, dict.fromkeys(WHEELS, 0.0), 0.01)
    assert 0.0 < max(u.values()) < 0.3  # one rate limited step down, not a jump


def test_the_calibrator_recovers_k_slope_from_parked_duty():
    k_true = 0.55
    exact = replaced(TERM, k_slope=k_true, deadband=0.0, rate_limit=0.0, max_duty=1.0)
    term = SlopeTerm(STATIONS, exact)
    cal = SlopeCalibrator(WHEELS, 0.3, CALIBRATOR)
    steer = dict.fromkeys(WHEELS, 0.0)
    for deg in (12.0, 20.0, 25.0, 15.0):
        p = -math.radians(deg)
        g = (G * math.sin(p), 0.0, -G * math.cos(p))
        duty = term.compute(g, steer, 0.01)  # what the loops settle to
        for _ in range(400):
            cal.update(0.01, True, 0.0, g, steer, duty)
    assert abs(cal.k - k_true) / k_true < 0.05


def test_the_calibrator_only_learns_parked_still_straight_on_a_real_slope():
    cal = SlopeCalibrator(WHEELS, 0.3, CALIBRATOR)
    steer, duty = dict.fromkeys(WHEELS, 0.0), dict.fromkeys(WHEELS, 0.2)
    g5 = (G * math.sin(-0.08), 0.0, -G * math.cos(0.08))  # 4.6 deg, too shallow
    g20 = (G * math.sin(-0.35), 0.0, -G * math.cos(0.35))
    cases = (
        (True, 0.0, g5, steer),
        (False, 0.0, g20, steer),
        (True, 0.05, g20, steer),
        (True, 0.0, g20, dict.fromkeys(WHEELS, 0.6)),
    )
    for args in cases:
        for _ in range(500):
            assert not cal.update(0.01, *args, duty)
    for _ in range(500):
        assert not cal.update(0.01, True, 0.0, g20, steer, duty, slipping=True)
    assert cal.k == 0.3 and cal.updates == 0


def test_the_observer_takes_the_load_and_does_not_double_kv():
    tau, k = 0.11, 12.0
    b = k / tau
    pid = Pid(PidGains(kp=0.1, ki=0.15, kv=1 / k, i_limit=0.4))
    obs = DisturbanceObserver(replaced(OBSERVER, b0=b, tau=tau, wo=20.0), 1, False)
    w = u = 0.0
    for step in range(600):
        d = 30.0 if step >= 300 else 0.0
        ua = obs.update(w, u, 0.01)
        u = pid.update(3.0, w, 0.01, u_add=ua)
        w += 0.01 * (-w / tau + b * u - d)
        if step == 299:
            assert abs(ua) < 0.01  # no load: nothing added
    assert abs(ua - d / b) < 0.01  # the observer carries the load
    assert abs(pid.integral) < 0.03  # not the integrator
    assert abs(w - 3.0) < 0.05


def test_the_observer_step_is_the_matrix_model():
    s = replaced(OBSERVER, b0=450.0, tau=0.016, wo=20.0)
    obs = DisturbanceObserver(s, 2, False)
    a_m, b_m, l_m = (np.array(x) for x in ObserverModel.matrices(2, s, 0.01))
    z = np.array([0.1, 0.0, 0.0])
    obs.update(0.1, 0.0, 0.01)
    z = a_m @ z
    rng = np.random.default_rng(1)
    for _ in range(50):
        y, u = float(rng.normal(0.1, 0.05)), float(rng.uniform(-0.3, 0.3))
        obs.update(y, u, 0.01)
        z = a_m @ z + b_m * u + l_m * (y - z[0])
        z[-1] = max(-s.out_limit * s.b0, min(s.out_limit * s.b0, z[-1]))
    assert np.allclose(obs.z, z, rtol=1e-12, atol=1e-12)


def test_the_observer_hold_eases_its_push_below_the_friction():
    s = replaced(OBSERVER, b0=450.0, tau=0.016, wo=20.0, hold_band=0.007, hold_cap=0.02)
    obs = DisturbanceObserver(s, 2, True)
    assert not obs.in_hold(0.01, 0.0) and not obs.in_hold(0.001, 0.5)
    assert obs.in_hold(0.005, 0.0) and obs.in_hold(2 * math.pi + 0.005, 0.0)
    obs.update(0.0, 0.0, 0.01)
    obs.u_add = 0.06  # learnt while moving
    obs.z[-1] = -0.06 * 450.0
    outs = [obs.update(0.3, 0.0, 0.01, freeze=True) for _ in range(10)]
    assert outs[0] == 0.06 - 2.0 * 0.01  # eased at rate_limit
    assert all(a >= b for a, b in zip(outs, outs[1:], strict=False))
    assert outs[-1] == 0.02
    assert abs(obs.z[-1] + 0.02 * 450.0) < 1e-9  # consistent: leaving the hold is bumpless
    assert obs.z[0] == 0.3 and obs.z[1] == 0.0


@pytest.mark.parametrize("bad", [(math.nan, 0.1, 0.01), (0.1, math.inf, 0.01), (0.1, 0.1, 0.0)])
def test_the_observer_ignores_inputs_it_cannot_use(bad):
    obs = DisturbanceObserver(OBSERVER, 1, False)
    obs.update(0.0, 0.0, 0.01)
    before = (list(obs.z), obs.u_add)
    assert obs.update(*bad) == before[1] and obs.z == before[0]
