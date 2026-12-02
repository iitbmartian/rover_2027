"""The velocity from several sensors."""

import numpy as np
import pytest
from rover_histogram_filter.velocity import VelocityFusion

pytestmark = pytest.mark.unit


def test_values_are_weighted_by_the_inverse_of_their_variance():
    f = VelocityFusion(variance_floor=0.0)
    f.update("a", 1.0, {"vx": (1.0, 0.01)}, 1.0)
    f.update("b", 1.0, {"vx": (2.0, 0.03)}, 1.0)
    v = f.fused(1.0)
    assert v.vx == pytest.approx((1.0 / 0.01 + 2.0 / 0.03) / (1 / 0.01 + 1 / 0.03))
    assert v.var_xy == pytest.approx(0.5 * (1 / (100 + 33.333333)) + 0.0)
    assert v.sources == 2


def test_a_sensor_that_has_not_spoken_for_the_timeout_is_left_out():
    f = VelocityFusion(timeout=0.5)
    f.update("a", 1.0, {"vx": (1.0, 0.01)}, 1.0)
    f.update("b", 2.0, {"vx": (3.0, 0.01)}, 1.0)
    assert f.fused(2.2).vx == pytest.approx(3.0) and f.fused(2.2).sources == 1
    stale = f.fused(5.0)
    assert (stale.vx, stale.vyaw, stale.sources) == (0.0, 0.0, 0)


def test_the_variance_floor_keeps_four_wheels_from_looking_four_times_surer():
    f = VelocityFusion(variance_floor=1e-3)
    for w in "abcd":
        f.update(w, 1.0, {"vx": (1.0, 1e-5), "vy": (0.0, 1e-5)}, 1.0)
    assert f.fused(1.0).var_xy == pytest.approx(1e-3)


def test_a_bad_value_is_dropped_and_a_bad_variance_replaced():
    f = VelocityFusion()
    assert not f.update("a", 1.0, {"vx": (np.nan, 0.1)}, 0.5)
    assert not f.update("a", np.nan, {"vx": (1.0, 0.1)}, 0.5)
    assert not f.update("a", 1.0, {"speed": (1.0, 0.1)}, 0.5)
    for bad in (np.nan, 0.0, -1.0, np.inf):
        assert f.update("a", 1.0, {"vx": (2.0, bad)}, 0.5)
        assert f.latest["a"][1]["vx"][1] == 0.5


def test_axes_are_fused_separately():
    f = VelocityFusion()
    f.update("wheel", 1.0, {"vx": (1.0, 0.01), "vy": (0.2, 0.01)}, 1.0)
    f.update("imu", 1.0, {"vyaw": (0.4, 0.01)}, 1.0)
    v = f.fused(1.0)
    assert (v.vx, v.vy, v.vyaw) == pytest.approx((1.0, 0.2, 0.4))


def test_smoothing_follows_a_step_with_the_time_constant_and_averages_noise_out():
    f = VelocityFusion(smoothing_time=0.5, variance_floor=0.0)
    f.update("a", 0.0, {"vx": (0.0, 0.01)}, 1.0)
    for k in range(1, 26):  # 0.5 s of a step to 1.0 at 50 Hz
        f.update("a", 0.02 * k, {"vx": (1.0, 0.01)}, 1.0)
    assert f.fused(0.5).vx == pytest.approx(1.0 - np.exp(-1.0), abs=0.03)
    rng = np.random.default_rng(1)
    g = VelocityFusion(smoothing_time=1.0, variance_floor=0.0)
    out = []
    for k in range(1000):
        g.update("a", 0.02 * k, {"vyaw": (rng.normal(0.0, 0.1), 0.01)}, 1.0)
        out.append(g.fused(0.02 * k).vyaw)
    assert np.std(out[200:]) < 0.03  # the readings had 0.1
    assert g.fused(19.98).var_yaw < 0.01


def test_no_smoothing_uses_the_latest_reading():
    f = VelocityFusion(smoothing_time=0.0)
    f.update("a", 0.0, {"vx": (0.0, 0.01)}, 1.0)
    f.update("a", 0.02, {"vx": (1.0, 0.01)}, 1.0)
    assert f.fused(0.02).vx == 1.0


@pytest.mark.parametrize(
    "timeout,floor,smoothing",
    [(0.0, 0.0, 0.0), (-1.0, 0.0, 0.0), (1.0, -1.0, 0.0), (1.0, 0.0, -1.0)],
)
def test_settings_that_cannot_work_are_refused(timeout, floor, smoothing):
    with pytest.raises(ValueError):
        VelocityFusion(timeout, floor, smoothing)
