"""The PID's options: each is off at its default, and does what it says when on."""

import dataclasses
import math
import random

import pytest
from rover_drive_control.pid.pid import Pid
from rover_drive_control.pid.pid_gains import PidGains

pytestmark = pytest.mark.unit

DT = 0.01
BASE = PidGains(kp=0.4, ki=2.0, kd=0.05, kv=0.06, ks=0.02, i_limit=0.5, hold_i_limit=0.2)


def same_run(a, b, extra=None, steps=400, seed=3):
    """Runs both loops on one random sequence; b gets the extra keyword arguments."""
    rng = random.Random(seed)
    for k in range(steps):
        sp, y = 3.0 * math.sin(0.05 * k), rng.gauss(0.0, 0.5)
        ua = a.update(sp, y, DT)
        ub = b.update(sp, y, DT, **(extra or {}))
        assert ua == ub and a.integral == b.integral and a.saturated == b.saturated


@pytest.mark.parametrize(
    "options",
    [
        dict(ref_delay=0.0, ref_tau=0.0),
        dict(kf=0.0, kf_band=0.05),
        dict(sp_k=0.0, sp_tau=0.1, sp_delay=0.1),
    ],
)
def test_an_option_at_zero_is_the_plain_loop(options):
    same_run(Pid(BASE), Pid(dataclasses.replace(BASE, **options)))


@pytest.mark.parametrize("extra", [dict(u_add=0.0), dict(u_lim=None), dict(u_lim=(-1.0, 1.0))])
def test_an_unused_added_duty_or_window_is_the_plain_loop(extra):
    same_run(Pid(BASE), Pid(BASE), extra)


def test_an_added_duty_counts_for_saturation():
    pid = Pid(PidGains(kp=0.0, ki=10.0, out_limit=1.0, i_limit=5.0))
    for _ in range(100):
        u = pid.update(10.0, 0.0, DT, u_add=0.95)
    assert 0.95 <= u <= 1.0
    assert pid.integral < 0.06  # the integrator saw 0.95 + I above the limit


def test_a_duty_added_that_is_not_finite_counts_as_zero():
    a, b = Pid(BASE), Pid(BASE)
    assert a.update(1.0, 0.0, DT) == b.update(1.0, 0.0, DT, u_add=math.nan)


def test_a_narrow_window_holds_the_duty_without_wind_up():
    pid = Pid(BASE)
    for _ in range(500):
        u = pid.update(2.0, 0.0, DT, u_lim=(-0.1, 0.1))
    assert u == 0.1 and pid.saturated
    assert pid.integral < 0.1


def test_the_window_always_keeps_zero():
    pid = Pid(PidGains(kp=1.0))
    assert pid.update(-1.0, 0.0, DT, u_lim=(0.2, 0.5)) == 0.0  # low above 0 is moved to 0


def test_the_reference_is_the_setpoint_delayed_by_ref_delay():
    pid = Pid(PidGains(kp=1.0, ref_delay=0.05))
    for _ in range(3):
        pid.update(0.0, 0.0, DT)
    errors = []
    for _ in range(8):
        pid.update(1.0, 0.0, DT)
        errors.append(pid.error)
    assert errors[:5] == [0.0] * 5 and errors[5] == pytest.approx(1.0)  # 5 steps late


def test_the_reference_lags_the_setpoint_by_ref_tau():
    pid = Pid(PidGains(kp=1.0, ref_tau=0.09))
    pid.update(0.0, 0.0, DT)
    pid.update(1.0, 0.0, DT)
    assert pid.error == pytest.approx(DT / (0.09 + DT))


def test_the_friction_push_acts_outside_its_band_only():
    pid = Pid(PidGains(kf=0.1, kf_band=0.01))
    assert pid.update(0.05, 0.0, DT) == pytest.approx(0.1)
    assert pid.update(-0.05, 0.0, DT) == pytest.approx(-0.1)
    assert pid.update(0.005, 0.0, DT) == pytest.approx(0.0)


def test_the_predictor_starts_from_the_measurement():
    pid = Pid(PidGains(kp=0.5, sp_k=10.0, sp_tau=0.1, sp_delay=0.05))
    assert pid.update(1.0, 0.4, DT) == pytest.approx(0.5 * (1.0 - 0.4))


def test_the_predictor_adds_what_the_model_did_within_the_delay():
    pid = Pid(PidGains(kp=0.5, sp_k=10.0, sp_tau=0.1, sp_delay=0.05))
    for _ in range(3):
        pid.update(1.0, 0.0, DT)
    assert pid.predictor.correction > 0.0  # the model moved, the delayed sample has not yet


def test_a_reset_clears_the_reference_and_the_predictor():
    pid = Pid(PidGains(kp=0.5, ref_tau=0.1, sp_k=10.0, sp_tau=0.1, sp_delay=0.05))
    for _ in range(10):
        pid.update(1.0, 0.0, DT)
    pid.update(math.nan, 0.0, DT)
    assert pid.predictor.correction == 0.0 and pid.reference.value == 0.0


@pytest.mark.parametrize(
    "changes",
    [dict(kp=0.9), dict(kv=0.08), dict(ks=0.06), dict(kp=0.05, kv=0.07, ks=0.0), dict(kf=0.08)],
)
def test_a_gain_change_gives_no_jump(changes):
    gains = PidGains(kp=0.3, kv=0.05, ks=0.03, i_limit=1.0)
    pid = Pid(gains)
    before = pid.update(2.0, 1.0, DT)
    pid.set_gains(dataclasses.replace(gains, **changes))
    assert pid.update(2.0, 1.0, DT) == pytest.approx(before, abs=1e-12)


def test_a_new_ki_keeps_the_integral():
    gains = PidGains(kp=0.3, ki=1.0, i_limit=1.0)
    pid = Pid(gains)
    for _ in range(30):
        pid.update(1.0, 0.0, DT)
    before = pid.integral
    pid.set_gains(dataclasses.replace(gains, ki=3.0))
    assert pid.integral == pytest.approx(before)  # stored already times ki


def test_a_new_kd_moves_the_derivative_into_the_integral():
    gains = PidGains(kp=0.3, ki=1.0, kd=0.2, d_filter_tau=0.02, i_limit=1.0)
    pid = Pid(gains)
    for k in range(30):
        pid.update(1.0, 0.01 * k, DT)
    total = pid.integral + pid.d_state
    pid.set_gains(dataclasses.replace(gains, kd=0.05))
    assert pid.integral + pid.d_state == pytest.approx(total)


def test_a_gain_change_keeps_the_angle_wrapping():
    pid = Pid(PidGains(kp=1.0, angular=True))
    pid.set_gains(PidGains(kp=2.0))
    assert pid.g.angular and pid.g.kp == 2.0


@pytest.mark.parametrize(
    "change",
    [dict(ref_delay=0.05, ref_tau=0.04), dict(ref_delay=0.0, ref_tau=0.0), dict(ref_delay=0.08)],
)
def test_a_reference_change_gives_no_jump(change):
    gains = PidGains(kp=0.5, kv=0.05, ref_delay=0.03, ref_tau=0.02, i_limit=1.0)
    pid = Pid(gains)
    for k in range(40):
        pid.update(0.02 * k, 0.01 * k, DT)
    before = pid.update(0.8, 0.4, DT)
    pid.set_gains(dataclasses.replace(gains, **change))
    after = pid.update(0.8, 0.4, DT)
    assert abs(after - before) < 0.5 * 0.05  # only the reference's own step is left


def test_turning_the_predictor_off_gives_no_jump():
    gains = PidGains(kp=0.5, i_limit=2.0, sp_k=10.0, sp_tau=0.1, sp_delay=0.05)
    pid = Pid(gains)
    for k in range(30):
        pid.update(1.0, 0.01 * k, DT)
    before = pid.update(1.0, 0.3, DT)
    pid.set_gains(dataclasses.replace(gains, sp_k=0.0))
    after = pid.update(1.0, 0.3, DT)
    assert abs(after - before) < 0.5 * 0.5 * 0.2 + 1e-9  # the model's own step is left


@pytest.mark.parametrize(
    "name", ["ref_delay", "ref_tau", "kf", "kf_band", "sp_k", "sp_tau", "sp_delay"]
)
def test_a_new_gain_that_is_negative_or_not_finite_is_refused(name):
    for bad in (-1.0, math.nan, math.inf):
        with pytest.raises(ValueError, match=name):
            dataclasses.replace(BASE, **{name: bad}).check("drive")
