"""A Smith predictor for a speed loop behind a known delay."""

import math
from collections import deque


class SmithPredictor:
    """A delay free first order model of the loop, sp_k rad/s per duty with lag sp_tau.

    The loop sees the measurement plus what the model says has happened in the last sp_delay,
    so it can be tuned as if the delay were not there. For speed loops only: a plain predictor
    does not reject a constant load on an integrating loop such as steering. Off with sp_k 0.

    Example:
        predictor = SmithPredictor()
        y = predictor.corrected(0.0, 0.01, gains)   # the measurement plus the correction
        predictor.advance(0.4, 0.01, gains)         # after the duty is known
    """

    def __init__(self):
        self.reset()

    def reset(self):
        self._model = None  # model output, None until the first measurement
        self._history = None
        self.correction = 0.0

    def corrected(self, measurement, dt, gains):
        if self._model is None:
            self._model = measurement
            self._history = deque([measurement] * (self._steps(dt, gains) + 1))
        self.correction = self._model - self._history[0]
        return measurement + self.correction

    def advance(self, u, dt, gains):
        """Moves the model one step with the duty just sent."""
        if self._model is None:
            return
        a = math.exp(-dt / gains.sp_tau) if gains.sp_tau > 0.0 else 0.0
        self._model = a * self._model + (1.0 - a) * gains.sp_k * u
        self._history.append(self._model)
        while len(self._history) > self._steps(dt, gains) + 1:
            self._history.popleft()

    @staticmethod
    def _steps(dt, gains):
        return int(round(gains.sp_delay / dt))
