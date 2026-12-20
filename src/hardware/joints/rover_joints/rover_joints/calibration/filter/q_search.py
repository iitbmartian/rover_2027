"""The q values of the filter that keep a replay closest to the encoder."""

import math
from dataclasses import replace
from itertools import product

from rover_joints.calibration.filter.filter_score import FilterScore
from rover_joints.calibration.fits.calibration_fit import FitError

COARSE = 1.0  # decades between the values of the first search
FINE = 0.25  # decades between the values of the second
Q_ANGLE = (-4.0, 2.0)  # decades searched: rad^2 per s
Q_RATE = (-2.0, 4.0)  # (rad/s)^2 per s


class QSearch:
    """A search over q_angle and q_rate with the r values held. Two passes: every decade, then a
    finer grid around the best.

    Example:
        best, score = QSearch(replay).run(noise)   # noise: a SteerFilterNoise with the r values
        best.q_rate, score.rms
    """

    def __init__(self, replay):
        self._replay = replay

    def run(self, noise):
        """(the SteerFilterNoise with the best q, its FilterScore)."""
        if len(self._replay) < 2:
            raise FitError("the moving recording has too few samples")
        best, _ = self._pass(noise, Q_ANGLE, Q_RATE, COARSE)
        angle, rate = math.log10(best.q_angle), math.log10(best.q_rate)
        half = COARSE / 2
        return self._pass(best, (angle - half, angle + half), (rate - half, rate + half), FINE)

    def _pass(self, noise, q_angle, q_rate, step):
        tries = (
            replace(noise, q_angle=10.0**angle, q_rate=10.0**rate)
            for angle, rate in product(self._decades(*q_angle, step), self._decades(*q_rate, step))
        )
        scored = [(tried, FilterScore.of(self._replay.run(tried))) for tried in tries]
        scored = [(tried, score) for tried, score in scored if math.isfinite(score.rms)]
        if not scored:
            raise FitError("the filter never found an angle in the moving recording")
        return min(scored, key=lambda found: found[1].rms)

    @staticmethod
    def _decades(low, high, step):
        count = round((high - low) / step)
        return [low + i * step for i in range(count + 1)]
