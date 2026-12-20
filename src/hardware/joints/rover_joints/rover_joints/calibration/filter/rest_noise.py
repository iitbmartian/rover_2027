"""The noise of the three steering sensors, from a wheel that stood still."""

import math

import numpy as np

from rover_joints.calibration.fits.calibration_fit import FitError
from rover_joints.calibration.samples.sample_recorder import COUNT_RANGE

TURN = 2.0 * math.pi
MIN_SAMPLES = 100  # a second of a board
MAX_MOVED = 40.0  # magnet counts (3.5 deg) of spread: more and the wheel was not at rest
QUANTUM = 1.0 / 12.0  # counts^2 of an encoder that only rounds: no spread is not no noise


class RestNoise:
    """The r values of the filter from samples of a wheel at rest: the spread of each sensor,
    in rad² for the encoder and the magnet and (rad/s)² for the rate sensor.

    Example:
        noise = RestNoise(samples, config.track.steer, config.calibration.steer).values()
        noise["r_magnet"]
    """

    def __init__(self, samples, settings, calibration):
        self._samples = [s for s in samples if math.isfinite(s.t)]
        self._settings, self._calibration = settings, calibration
        if len(self._samples) < MIN_SAMPLES:
            raise FitError(f"the rest has {len(self._samples)} samples: {MIN_SAMPLES} are needed")

    def values(self):
        """{r_encoder, r_magnet, r_rate}; FitError when the wheel moved or a sensor sent nothing."""
        return {
            "r_encoder": self._encoder(),
            "r_magnet": self._magnet(),
            "r_rate": self._rate(),
        }

    def _known(self, name):
        values = np.array([getattr(s, name) for s in self._samples], dtype=float)
        values = values[np.isfinite(values)]
        if len(values) < MIN_SAMPLES:
            raise FitError(f"the {name} sent {len(values)} values: {MIN_SAMPLES} are needed")
        return values

    def _magnet(self):
        counts = np.array([self._calibration.magnet(v) for v in self._known("magnet")])
        angles = counts * TURN / self._settings.magnet_counts_per_rev
        mean = math.atan2(float(np.sin(angles).sum()), float(np.cos(angles).sum()))
        away = (angles - mean + math.pi) % TURN - math.pi
        if np.ptp(away) * self._settings.magnet_counts_per_rev / TURN > MAX_MOVED:
            raise FitError("the magnet moved during the rest: keep the wheel still")
        return max(float(np.var(away)), self._floor(self._settings.magnet_counts_per_rev))

    def _encoder(self):
        raw = self._known("encoder")
        steps = (np.diff(raw) + COUNT_RANGE / 2) % COUNT_RANGE - COUNT_RANGE / 2
        counts = np.concatenate(([0.0], np.cumsum(steps)))
        if np.ptp(counts) * 4096.0 / self._settings.encoder_counts_per_rev > MAX_MOVED:
            raise FitError("the steering encoder moved during the rest: keep the wheel still")
        rad = TURN / self._settings.encoder_counts_per_rev
        return max(float(np.var(counts)), QUANTUM) * rad * rad

    def _rate(self):
        rates = np.array([self._calibration.rate(v) for v in self._known("rate")])
        return max(float(np.var(rates)), 1e-12)

    @staticmethod
    def _floor(counts_per_turn):
        """A magnet that reads the same value every time is one count of rounding, not none."""
        return QUANTUM * (TURN / counts_per_turn) ** 2
