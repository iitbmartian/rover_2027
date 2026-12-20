"""The filter values of one wheel, each fitted from recordings of its steering."""

from dataclasses import replace

import numpy as np

from rover_joints.calibration.filter.filter_replay import FilterReplay
from rover_joints.calibration.filter.filter_score import FilterScore
from rover_joints.calibration.filter.q_search import QSearch
from rover_joints.calibration.filter.rest_noise import RestNoise
from rover_joints.calibration.fits.calibration_fit import FitError
from rover_joints.calibration.fits.wheel_fits import FitResult
from rover_joints.calibration.samples.sample_recorder import COUNT_RANGE
from rover_joints.wheels.parameters.filter_parameters import NOISE

SEARCHED = 2000  # samples (20 s of a board) the search replays: the busiest stretch
SIGNIFICANT = 4  # figures kept in the file
MIN_MOVED = 1000  # quadrature counts (about 22 deg) the moving recording has to cover
MIN_SAMPLES = 100


def busiest(samples, length):
    """The `length` samples in a row over which the encoder moved most, in time order."""
    if len(samples) <= length:
        return list(samples)
    encoder = np.array([s.encoder for s in samples], dtype=float)
    steps = np.diff(encoder, prepend=encoder[0])
    steps = np.nan_to_num(np.abs((steps + COUNT_RANGE / 2) % COUNT_RANGE - COUNT_RANGE / 2))
    start = int(np.argmax(np.convolve(steps, np.ones(length), "valid")))
    return list(samples[start : start + length])


class FilterFits:
    """settings: the SteerFilterSettings of the wheel (its noise is the old one), calibration: its
    steering MotorCalibration.

    Example:
        fits = FilterFits(config.track.steer, config.calibration.steer)
        rest = fits.rest(rest_samples)               # {r_encoder, r_magnet, r_rate}
        found = fits.fit(rest, moving_samples)       # a FitResult with the five values
        trace, score = fits.replay(moving_samples, found.steer)
    """

    def __init__(self, settings, calibration):
        self._settings, self._calibration = settings, calibration

    def rest(self, samples):
        """The r values of a wheel at rest."""
        return RestNoise(samples, self._settings, self._calibration).values()

    def noise(self, values):
        """A SteerFilterNoise: the old noise with these values put over it."""
        return replace(self._settings.noise, **{k: float(v) for k, v in values.items()})

    def replay(self, samples, values):
        """(the ReplayTrace, the FilterScore) of the samples with these values."""
        trace = self._replay(samples).run(self.noise(values))
        return trace, FilterScore.of(trace)

    def _replay(self, samples):
        """The encoder is left out of the filter: it is the truth the angle is judged against."""
        return FilterReplay(samples, self._settings, self._calibration, fuse_encoder=False)

    def fit(self, rest, moving):
        """The FitResult with the rest's r values and the q values that keep the moving recording
        closest to the encoder. FitError says what is missing."""
        self._check_moved(moving)
        replay = self._replay(busiest(moving, SEARCHED))
        noise, _ = QSearch(replay).run(self.noise(rest))
        values = {k: float(f"{getattr(noise, k):.{SIGNIFICANT}g}") for k in NOISE}
        whole = self._replay(moving)
        new = FilterScore.of(whole.run(self.noise(values)))
        old = FilterScore.of(whole.run(self._settings.noise))
        return FitResult(
            f"the angle without the encoder is {new.degrees[0]:.2f} deg off on average, "
            f"{new.degrees[1]:.2f} deg at most, {new.lag * 1000:.0f} ms behind "
            f"(values of the file: {old.degrees[0]:.2f}, {old.degrees[1]:.2f} deg, "
            f"{old.lag * 1000:.0f} ms)",
            values,
            numbers={"new": new, "old": old},
        )

    @staticmethod
    def _check_moved(moving):
        counts = np.array([s.encoder for s in moving], dtype=float)
        counts = counts[np.isfinite(counts)]
        if len(counts) < MIN_SAMPLES:
            raise FitError(f"the moving recording has {len(counts)} encoder counts")
        steps = (np.diff(counts) + COUNT_RANGE / 2) % COUNT_RANGE - COUNT_RANGE / 2
        if np.ptp(np.cumsum(steps)) < MIN_MOVED:
            raise FitError(f"the steering encoder moved less than {MIN_MOVED} counts")
