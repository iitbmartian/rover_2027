"""An extended Kalman filter with sequential updates, and the guards a filter that adapts needs.

It knows nothing of the adaptation: update() returns everything a law needs (innovation, gain, the
covariances before and after) and the caller decides what to do with it.
"""

from dataclasses import dataclass

import numpy as np
from scipy.stats import chi2

from rover_aekf_paper.model import ANGLES, PLANAR, N, jacobian, propagate, wrap


@dataclass(frozen=True)
class Source:
    """One sensor: the states it measures (in order) and its first covariance if none is sent."""

    name: str
    states: tuple
    default_variance: float = 0.01

    @property
    def size(self):
        return len(self.states)

    @property
    def selection(self):
        h = np.zeros((self.size, N))
        for row, state in enumerate(self.states):
            h[row, state] = 1.0
        return h


@dataclass
class UpdateInfo:
    """What one correction produced, for an adaptation law. `gated` is true when it was refused."""

    source: Source
    innovation: np.ndarray  # z - h(x-)
    residual: np.ndarray  # z - h(x+), None when gated
    innovation_covariance: np.ndarray  # S = H P- H^T + R
    gain: np.ndarray  # K, None when gated
    prior: np.ndarray  # P-
    posterior: np.ndarray  # P+
    mahalanobis: float
    gated: bool


def symmetric(m):
    return 0.5 * (m + m.T)


MAX_CONDITION = 1e12  # of S, beyond it the inverse is noise


def conditioned(m):
    """True when the matrix can be inverted with a result worth using."""
    return bool(np.linalg.cond(m) < MAX_CONDITION)


def positive_definite(m):
    """True for a finite symmetric matrix whose smallest eigenvalue is above zero."""
    if not np.all(np.isfinite(m)):
        return False
    return bool(np.linalg.eigvalsh(symmetric(m))[0] > 0.0)


class EkfCore:
    def __init__(self, p0_diag, planar=True, gate_probability=1.0, max_trace=1e6):
        if len(p0_diag) != N:
            raise ValueError(f"p0_diag needs {N} values, got {len(p0_diag)}")
        self.p0 = np.diag(np.asarray(p0_diag, dtype=float))
        self.x = np.zeros(N)
        self.P = self.p0.copy()
        self.planar = planar
        self.gate_probability = gate_probability
        self.max_trace = max_trace
        self.resets = 0
        self.skipped = 0  # corrections refused for a covariance that is not positive definite
        self._gates = {}
        self.last_f = np.eye(N)  # of the last prediction
        self.previous_posterior = self.P.copy()  # P+ before the last prediction
        self._flatten()

    def threshold(self, size):
        """Mahalanobis distance squared above which a measurement of `size` values is an outlier."""
        if self.gate_probability >= 1.0:
            return np.inf
        if size not in self._gates:
            self._gates[size] = float(chi2.ppf(self.gate_probability, size))
        return self._gates[size]

    def predict(self, dt, q_step):
        """Move the state forward dt seconds. q_step is the 12 values of the noise of this step."""
        self.previous_posterior = self.P.copy()
        f = jacobian(self.x, dt)
        self.x = propagate(self.x, dt)
        self.x[list(ANGLES)] = wrap(self.x[list(ANGLES)])
        self.P = symmetric(f @ self.P @ f.T + np.diag(q_step))
        self.last_f = f
        self._flatten()
        self._guard()
        return f

    def update(self, source, z, r):
        """Correct with a measurement z of `source`, whose noise covariance is r."""
        h = source.selection
        angle = np.array([s in ANGLES for s in source.states])
        innovation = np.asarray(z, dtype=float) - h @ self.x
        innovation[angle] = wrap(innovation[angle])
        prior = self.P
        s = symmetric(h @ prior @ h.T + r)
        if not positive_definite(s) or not np.all(np.isfinite(innovation)) or not conditioned(s):
            self.skipped += 1
            return UpdateInfo(source, innovation, None, s, None, prior, prior, np.nan, True)
        s_inverse = np.linalg.inv(s)
        distance = float(innovation @ s_inverse @ innovation)
        if distance > self.threshold(source.size):
            return UpdateInfo(source, innovation, None, s, None, prior, prior, distance, True)
        gain = prior @ h.T @ s_inverse
        self.x = self.x + gain @ innovation
        self.x[list(ANGLES)] = wrap(self.x[list(ANGLES)])
        i_kh = np.eye(N) - gain @ h
        self.P = symmetric(i_kh @ prior @ i_kh.T + gain @ r @ gain.T)  # Joseph form
        self._flatten()
        self._guard()
        residual = np.asarray(z, dtype=float) - h @ self.x
        residual[angle] = wrap(residual[angle])
        return UpdateInfo(source, innovation, residual, s, gain, prior, self.P, distance, False)

    def _flatten(self):
        """In two_d_mode the height, roll, pitch and their rates stay at zero."""
        if self.planar:
            self.x[list(PLANAR)] = 0.0
            self.P[list(PLANAR), :] = 0.0
            self.P[:, list(PLANAR)] = 0.0

    def _guard(self):
        """Start the covariance again when it is not finite or has grown beyond all use."""
        if not np.all(np.isfinite(self.x)) or not np.all(np.isfinite(self.P)):
            self.x = np.where(np.isfinite(self.x), self.x, 0.0)
        if not np.all(np.isfinite(self.P)) or np.trace(self.P) > self.max_trace:
            self.P = self.p0.copy()
            self.resets += 1
            self._flatten()
