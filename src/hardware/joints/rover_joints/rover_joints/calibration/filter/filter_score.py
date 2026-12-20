"""How far a replay is from the steering encoder, which is taken as true."""

import math
from dataclasses import dataclass

import numpy as np

from rover_joints.calibration.filter.filter_replay import SETTLE

MAX_LAG = 0.3  # s searched for the lag
LAG_STEP = 0.005  # s


@dataclass(frozen=True)
class FilterScore:
    """mean and worst: |angle - encoder| in rad; rms: the root mean square of it, which the fit
    keeps small; lag: seconds the filter's angle is behind the encoder (negative: ahead).
    """

    mean: float
    worst: float
    rms: float
    lag: float

    @property
    def degrees(self):
        """(mean, worst) in degrees, for the screen."""
        return math.degrees(self.mean), math.degrees(self.worst)

    @staticmethod
    def of(trace):
        """The score of a ReplayTrace. NaN everywhere when the filter never had an angle."""
        keep = (
            (trace.t > trace.t[0] + SETTLE) & np.isfinite(trace.angle) & np.isfinite(trace.encoder)
        )
        if keep.sum() < 2:
            return FilterScore(math.nan, math.nan, math.nan, math.nan)
        error = (trace.angle[keep] - trace.encoder[keep] + math.pi) % (2 * math.pi) - math.pi
        return FilterScore(
            float(np.mean(np.abs(error))),
            float(np.max(np.abs(error))),
            float(np.sqrt(np.mean(error**2))),
            FilterScore._lag(trace.t[keep], np.unwrap(trace.angle[keep]), trace.encoder[keep]),
        )

    @staticmethod
    def _lag(t, angle, encoder):
        """The delay of the encoder that makes it fit the angle best."""
        best, found = math.inf, 0.0
        for lag in np.arange(-MAX_LAG, MAX_LAG + LAG_STEP, LAG_STEP):
            inside = (t - lag >= t[0]) & (t - lag <= t[-1])
            if inside.sum() < 2:
                continue
            behind = np.interp(t[inside] - lag, t, encoder)
            offset = np.mean(angle[inside] - behind)  # the two are lined up, not equal
            rms = float(np.sqrt(np.mean((angle[inside] - behind - offset) ** 2)))
            if rms < best:
                best, found = rms, float(lag)
        return found
