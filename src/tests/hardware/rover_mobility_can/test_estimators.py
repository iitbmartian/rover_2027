"""Steering filter and wheel speed from counts."""

import math

import pytest
from rover_mobility_can.estimators import SteerEstimator, TickVelocity, signed_tick_delta

pytestmark = pytest.mark.unit

DT = 0.01


def test_the_filter_starts_from_the_first_absolute_angle():
    e = SteerEstimator()
    e.update((0.5, 0.5, 0.0))
    assert e.theta == pytest.approx(0.5, abs=1e-6)


def test_the_filter_tracks_a_constant_turn():
    e, theta, rate = SteerEstimator(), 0.0, 0.4
    for _ in range(300):
        theta += rate * DT
        e.predict(DT)
        e.update((theta, theta, rate))
    assert e.theta == pytest.approx(theta, abs=0.02)
    assert e.theta_dot == pytest.approx(rate, abs=0.05)


def test_the_filter_follows_across_pi():
    e = SteerEstimator()
    e.update((math.pi - 0.05, math.pi - 0.05, 0.0))
    for _ in range(50):
        e.predict(DT)
        e.update((-math.pi + 0.05, -math.pi + 0.05, 0.0))
    assert abs(math.remainder(e.theta - (-math.pi + 0.05), 2 * math.pi)) < 0.02


def test_the_prediction_noise_does_not_depend_on_the_sample_rate():
    slow, fast = SteerEstimator(), SteerEstimator()
    slow.reset(0.0)
    fast.reset(0.0)
    slow.predict(0.1)
    for _ in range(40):
        fast.predict(0.0025)
    assert fast.P[0, 0] == pytest.approx(slow.P[0, 0], rel=0.1)
    assert fast.P[1, 1] == pytest.approx(slow.P[1, 1], rel=0.1)


def test_a_long_gap_does_not_run_away():
    e = SteerEstimator()
    e.reset(0.0, 1.0)
    e.predict(60.0)
    assert 0.0 < e.theta < 0.2
    assert abs(e.theta_dot) < 2e-3


def test_a_sensor_that_is_not_trusted_has_no_effect():
    a, b = SteerEstimator(), SteerEstimator()
    for _ in range(100):
        a.predict(DT)
        b.predict(DT)
        a.update((0.3, 0.3, 0.0), trust=(0, 1, 1))
        b.update((99.0, 0.3, 0.0), trust=(0, 1, 1))
    assert a.theta == pytest.approx(b.theta, abs=1e-9)


@pytest.mark.parametrize("bad", [math.nan, math.inf])
def test_a_value_that_is_not_finite_is_left_out(bad):
    e = SteerEstimator()
    e.update((0.3, 0.3, 0.0))
    e.update((bad, 0.3, bad))
    assert e.theta == pytest.approx(0.3, abs=1e-6)
    assert math.isfinite(e.theta_dot)


@pytest.mark.parametrize(
    "settings",
    [
        {"r_diag": (0.0, 0.02, 0.01)},
        {"r_diag": (math.nan, 0.02, 0.01)},
        {"q_diag": (-1.0, 0.01)},
        {"t_motor": 0.0},
    ],
)
def test_bad_filter_settings_are_refused(settings):
    with pytest.raises(ValueError, match=next(iter(settings))):
        SteerEstimator(**settings)


def test_counter_difference_across_rollover():
    assert signed_tick_delta(5, 65530, 1 << 16) == 11
    assert signed_tick_delta(65530, 5, 1 << 16) == -11


def counted(samples=20):
    """20 Hz samples, 100 counts each, so 2000 counts/s. Returns the counter and the last time."""
    v, t, c = TickVelocity(counter_bits=16, window=0.1), 100.0, 65000
    for _ in range(samples):
        v.add(t, c % 65536)
        t += 0.05
        c += 100
    return v, t - 0.05


def test_speed_over_the_window_and_stale_data():
    v, last = counted()
    assert v.rate(now=last) == pytest.approx(2000.0)
    assert v.rate(now=last + 1.0) is None


def test_after_the_clock_jumps_back_old_data_is_stale():
    v, last = counted()
    assert v.rate(now=last - 50.0) is None
    v.add(10.0, 100)
    assert v.rate(now=10.0) is None  # one sample on the new time
    v.add(10.05, 200)
    assert v.rate(now=10.05) == pytest.approx(2000.0)


def test_a_rate_only_first_sample_does_not_start_the_filter():
    e = SteerEstimator()
    e.update((None, None, 0.5))
    assert not e.initialised
    e.update((None, 0.8, 0.0))  # a quadrature angle may start it
    assert e.initialised
    assert e.theta == pytest.approx(0.8, abs=1e-6)


def test_one_late_stamp_is_dropped_and_the_speed_window_is_kept():
    v = TickVelocity(counter_bits=16, window=0.1)
    for t, c in [(1.0, 0), (1.05, 100), (1.10, 200), (1.08, 150), (1.15, 300)]:
        v.add(t, c)
    assert v.rate(now=1.15) == pytest.approx(2000.0)


def test_a_counter_step_of_exactly_half_the_range_counts_forward():
    # 32768 is as far one way as the other: chosen as forward, the same in both directions
    assert signed_tick_delta(32768, 0, 1 << 16) == 32768
    assert signed_tick_delta(0, 32768, 1 << 16) == 32768
