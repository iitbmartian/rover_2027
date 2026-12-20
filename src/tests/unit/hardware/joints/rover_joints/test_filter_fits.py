"""The filter fit on recordings made here with known noise: the r values of a rest, the q values
of a moving run, and what is refused."""

import math
from dataclasses import replace

import pytest
from rover_configs import ConfigFiles
from rover_joints.calibration.filter.filter_fits import FilterFits, busiest
from rover_joints.calibration.filter.filter_replay import FilterReplay
from rover_joints.calibration.filter.filter_score import FilterScore
from rover_joints.calibration.fits.calibration_fit import FitError
from rover_joints.calibration.harmonic_correction import HarmonicCorrection
from rover_joints.calibration.samples.sample_recorder import Sample
from rover_joints.calibration.session.wheel_config import WheelConfig
from rover_joints.wheels.steering.steer_filter import SteerFilterNoise
from steering_recordings import (
    COUNTS,
    ENCODER_SIGMA,
    MAGNET_SIGMA,
    RATE_SIGMA,
    at_rest,
    moving,
    recording,
)

pytestmark = pytest.mark.unit


@pytest.fixture(scope="module")
def config():
    return WheelConfig.read(ConfigFiles(share=None), "fr")


@pytest.fixture(scope="module")
def calibration(config):
    """The steering calibration of the files, with a magnet that has no error over a turn: the
    recordings made here have none."""
    return replace(config.calibration.steer, harmonics=HarmonicCorrection())


@pytest.fixture(scope="module")
def fits(config, calibration):
    return FilterFits(config.track.steer, calibration)


def test_the_rest_gives_the_variance_of_each_sensor(config, fits):
    found = fits.rest(at_rest(config))
    rad = 2 * math.pi / 4096
    assert found["r_magnet"] == pytest.approx((MAGNET_SIGMA * rad) ** 2, rel=0.3)
    assert found["r_rate"] == pytest.approx(RATE_SIGMA**2, rel=0.3)
    assert found["r_encoder"] == pytest.approx((ENCODER_SIGMA * 2 * math.pi / COUNTS) ** 2, rel=0.4)


def test_a_rest_that_has_no_spread_is_one_count_of_rounding_not_zero(config, fits):
    found = fits.rest(at_rest(config, 3.0, noise=0.0))
    assert all(value > 0.0 for value in found.values())


def test_a_wheel_that_moved_during_the_rest_is_refused(config, fits):
    rest = recording(config, 3.0, lambda t: 0.1 * t, lambda t: 0.1)
    with pytest.raises(FitError, match="moved during the rest"):
        fits.rest(rest)


def test_a_rest_with_too_few_samples_is_refused(config, fits):
    with pytest.raises(FitError, match="samples"):
        fits.rest(at_rest(config, 0.5))


def test_the_fitted_q_follows_the_encoder_closer_than_a_filter_that_barely_moves(config, fits):
    run = moving(config)
    rest = fits.rest(at_rest(config))
    found = fits.fit(rest, run)
    stiff = {**found.steer, "q_angle": 1e-7, "q_rate": 1e-7}
    _, fitted = fits.replay(run, found.steer)
    _, slow = fits.replay(run, stiff)
    assert fitted.rms < 0.7 * slow.rms
    assert math.degrees(fitted.worst) < 2.0
    assert set(found.steer) == {"q_angle", "q_rate", "r_encoder", "r_magnet", "r_rate"}
    assert found.steer["r_magnet"] == pytest.approx(rest["r_magnet"], rel=1e-3)


def test_the_fit_is_not_worse_than_the_values_of_the_file(config, fits):
    found = fits.fit(fits.rest(at_rest(config)), moving(config))
    assert found.numbers["new"].rms <= found.numbers["old"].rms * 1.05
    assert "deg" in found.message


def test_a_replay_runs_the_node_filter_with_the_noise_it_is_given(config, calibration):
    run = moving(config, 8.0)
    replay = FilterReplay(run, config.track.steer, calibration)
    trace = replay.run(SteerFilterNoise(r_magnet=1e-9, r_encoder=1e-3, r_rate=1.0))
    assert math.isfinite(FilterScore.of(trace).rms) and len(trace.t) == len(run)


def test_a_recording_in_which_the_steering_stood_still_is_refused(config, fits):
    still = at_rest(config, 5.0)
    with pytest.raises(FitError, match="moved less"):
        fits.fit(fits.rest(still), still)


def test_the_search_replays_the_busiest_stretch_of_a_long_recording(config):
    quiet = recording(config, 20.0, lambda t: 0.0, lambda t: 0.0)
    busy = moving(config, 10.0)
    rebased = [Sample(t=s.t + 20.0, encoder=s.encoder, magnet=s.magnet, rate=s.rate) for s in busy]
    assert busiest(quiet + rebased, 1000)[0].t >= 19.0
