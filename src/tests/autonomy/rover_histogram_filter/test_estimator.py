"""The localizer: time, the order of events, what it refuses and what it reports."""

import numpy as np
import pytest
from rover_histogram_filter.estimator import Localizer, localizer_from
from rover_histogram_filter.grid import GridSettings, HistogramFilter
from rover_histogram_filter.settings import DEFAULTS
from rover_histogram_filter.velocity import VelocityFusion

pytestmark = pytest.mark.unit


def localizer(**kwargs):
    grid = HistogramFilter(GridSettings(position_noise=0.02, yaw_noise=0.01))
    return Localizer(grid, VelocityFusion(0.5, 1e-4), **kwargs)


def drive(loc, seconds, vx=0.5, vyaw=0.0, start=0.0):
    t = start
    for _ in range(int(seconds * 20)):
        t += 0.05
        loc.velocity("wheel", t, {"vx": (vx, 0.01), "vy": (0.0, 0.01), "vyaw": (vyaw, 0.01)}, 1.0)
        loc.step(t)
    return t


def test_the_first_step_only_sets_the_time():
    loc = localizer()
    assert not loc.step(10.0)
    assert loc.state().x == pytest.approx(0.0, abs=0.05)


def test_driving_moves_the_estimate_and_it_reports_dead_reckoning():
    loc = localizer()
    t = drive(loc, 10.0)
    s = loc.state()
    assert s.x == pytest.approx(5.0, abs=0.15) and s.velocity[0] == pytest.approx(0.5)
    report = loc.report(t)
    assert report["dead_reckoning"] and report["corrections"] == 0
    assert report["seconds_since_correction"] is None and report["velocity_sources"] == 1


def test_a_gps_fix_corrects_the_drift_and_the_report_says_so():
    loc = localizer()
    t = drive(loc, 10.0, vx=0.5 * 1.1)  # the wheels read 10 % too high
    assert loc.state().x > 5.3
    drifted = loc.state().x
    for _ in range(30):
        assert loc.gps(t, 5.0, 0.0, 0.04, 0.04, 1.0)
    assert abs(loc.state().x - 5.0) < 0.5 * abs(drifted - 5.0)  # the belief was sure of itself
    report = loc.report(t + 1.0)
    assert not report["dead_reckoning"] and report["seconds_since_correction"] == pytest.approx(1.0)


def test_a_fix_without_a_variance_uses_the_default():
    loc = localizer()
    drive(loc, 2.0)
    assert loc.gps(2.0, 1.0, 0.0, np.nan, 0.0, 1.0)
    assert not loc.gps(2.0, np.nan, 0.0, 1.0, 1.0, 1.0)
    assert loc.report()["refused"] == 1


def test_a_long_gap_is_not_integrated():
    loc = localizer(max_dt=0.5)
    t = drive(loc, 2.0)
    x = loc.state().x
    loc.velocity("wheel", t + 30.0, {"vx": (0.5, 0.01)}, 1.0)
    assert not loc.step(t + 30.0)
    assert loc.state().x == pytest.approx(x, abs=1e-6) and loc.report()["long_gaps"] == 1


def test_a_time_that_goes_back_or_is_not_finite_changes_nothing():
    loc = localizer()
    t = drive(loc, 1.0)
    x = loc.state().x
    for bad in (t, t - 1.0, np.nan, np.inf):
        assert not loc.step(bad)
    assert loc.state().x == pytest.approx(x, abs=1e-9)


def test_the_tilt_goes_to_the_output_and_the_yaw_only_when_asked():
    wide = GridSettings(position_noise=0.02, yaw_noise=0.3, start_yaw_sigma=0.5)
    off = Localizer(HistogramFilter(wide), VelocityFusion())
    on = Localizer(HistogramFilter(wide), VelocityFusion(), yaw_absolute=True)
    for loc in (off, on):
        drive(loc, 1.0)
        assert loc.attitude(0.1, -0.05, 0.8, 0.01, 1.0)
        assert (loc.state().roll, loc.state().pitch) == (0.1, -0.05)
    assert abs(off.state().yaw) < 0.1 and on.state().yaw == pytest.approx(0.8, abs=0.2)
    assert not off.attitude(np.nan, 0.0, 0.0, 0.1, 1.0) and off.report()["refused"] == 1


def test_the_localizer_is_built_from_the_parameters_of_the_node():
    loc = localizer_from(dict(DEFAULTS) | {"use_imu": True, "sources.imu.yaw_absolute": True})
    assert loc.yaw_absolute and loc.grid.s.yaw_bins == 36
    assert not localizer_from(dict(DEFAULTS)).yaw_absolute  # the IMU is off
