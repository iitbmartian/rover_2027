"""An unscented Kalman filter written for the rover: prediction through sigma points, with guards.

Prediction: 2n+1 sigma points of the states that are not held (scaled unscented transform), each
moved by the motion model, give the mean and covariance. The angles are not wrapped while the
points are spread and moved, so their mean and differences are ordinary ones, only the result is
wrapped.

Correction: every measurement here is a direct reading of some states, so h is linear, and for a
linear h the unscented transform gives exactly the Kalman equations. They are used as such, in the
Joseph form, which keeps P positive.

Guards, because a covariance that stops being positive definite turns a UKF into not a number: P is
made symmetric after every step, a square root that fails is repaired by clipping the eigenvalues
(and counted), a measurement that is not finite, an outlier or one with a singular S is refused, and
a state or covariance that is not finite, or has grown beyond use, is started again.
"""

from dataclasses import dataclass

import numpy as np
from scipy.stats import chi2

from rover_ukf_custom.model import ANGLES, PLANAR, N, propagate_many, wrap

MAX_CONDITION = 1e12  # of S, beyond it the inverse is noise
EIGENVALUE_FLOOR = 1e-12  # of a repaired covariance


@dataclass(frozen=True)
class Source:
    """One sensor: the states it measures (in order) and its variance if a message sends none."""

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
    """What one correction produced. `gated` is true when it was refused."""

    innovation: np.ndarray
    mahalanobis: float
    gated: bool


def symmetric(m):
    return 0.5 * (m + m.T)


def square_root(m):
    """(L with L L' = m, whether m had to be repaired to have one)."""
    try:
        return np.linalg.cholesky(m), False
    except np.linalg.LinAlgError:
        values, vectors = np.linalg.eigh(symmetric(m))
        return vectors * np.sqrt(np.maximum(values, EIGENVALUE_FLOOR)), True


def weights(n, alpha, beta, kappa):
    """(spread n + lambda, weights of the mean, weights of the covariance) for 2n+1 points."""
    if not (np.isfinite([alpha, beta, kappa]).all() and alpha > 0.0 and n + kappa > 0.0):
        raise ValueError(f"alpha {alpha} and kappa {kappa} give no sigma points for {n} states")
    spread = alpha * alpha * (n + kappa)
    lam = spread - n
    mean = np.full(2 * n + 1, 0.5 / spread)
    mean[0] = lam / spread
    covariance = mean.copy()
    covariance[0] += 1.0 - alpha * alpha + beta
    return spread, mean, covariance


def unscented_prediction(x, p, f, spread, mean_weights, covariance_weights):
    """(mean, covariance, repaired) of f(X) for X with mean x and covariance p.

    f takes the sigma points as rows and returns them moved.
    """
    root, repaired = square_root(spread * p)
    points = np.vstack((x, x + root.T, x - root.T))
    moved = f(points)
    # about the middle point, which keeps the sum exact when the weights are large
    mean = moved[0] + mean_weights @ (moved - moved[0])
    difference = moved - mean
    covariance = (covariance_weights[:, None] * difference).T @ difference
    return mean, symmetric(covariance), repaired


class UkfCore:
    def __init__(
        self,
        p0_diag,
        planar=True,
        gate_probability=1.0,
        max_trace=1e6,
        alpha=1.0,
        beta=2.0,
        kappa=0.0,
        model=propagate_many,
    ):
        if len(p0_diag) != N:
            raise ValueError(f"p0_diag needs {N} values, got {len(p0_diag)}")
        if not np.all(np.isfinite(p0_diag)) or np.min(p0_diag) <= 0.0:
            raise ValueError("p0_diag values must be finite and above zero")
        self.p0 = np.diag(np.asarray(p0_diag, dtype=float))
        self.x = np.zeros(N)
        self.P = self.p0.copy()
        self.model = model
        # the states that get sigma points: held states have no variance to spread
        self.free = [i for i in range(N) if not (planar and i in PLANAR)]
        self.held = [i for i in range(N) if i not in self.free]
        self.spread, self.mean_weights, self.covariance_weights = weights(
            len(self.free), alpha, beta, kappa
        )
        self.gate_probability = gate_probability
        self.max_trace = max_trace
        self.resets = 0
        self.repairs = 0  # square roots that needed the covariance repaired
        self.skipped = 0  # corrections refused for an S that cannot be inverted
        self._gates = {}
        self._hold()

    def threshold(self, size):
        """Mahalanobis distance squared above which a measurement of `size` values is an outlier."""
        if self.gate_probability >= 1.0:
            return np.inf
        if size not in self._gates:
            self._gates[size] = float(chi2.ppf(self.gate_probability, size))
        return self._gates[size]

    def predict(self, dt, q_step):
        """Move the state dt seconds on. q_step is the 12 values of the noise of this step."""
        free = self.free

        def move(parts):
            full = np.zeros((len(parts), N))
            full[:, free] = parts
            return self.model(full, dt)[:, free]

        mean, covariance, repaired = unscented_prediction(
            self.x[free],
            self.P[np.ix_(free, free)],
            move,
            self.spread,
            self.mean_weights,
            self.covariance_weights,
        )
        self.repairs += repaired
        self.x[free] = mean
        self.P[np.ix_(free, free)] = covariance + np.diag(np.asarray(q_step, dtype=float)[free])
        self._finish()

    def update(self, source, z, r):
        """Correct with a measurement z of `source`, whose noise covariance is r."""
        h = source.selection
        angle = np.array([s in ANGLES for s in source.states])
        innovation = np.asarray(z, dtype=float) - h @ self.x
        innovation[angle] = wrap(innovation[angle])
        s = symmetric(h @ self.P @ h.T + r)
        usable = np.all(np.isfinite(innovation)) and np.all(np.isfinite(s))
        if not usable or np.linalg.eigvalsh(s)[0] <= 0.0 or np.linalg.cond(s) >= MAX_CONDITION:
            self.skipped += 1
            return UpdateInfo(innovation, np.nan, True)
        s_inverse = np.linalg.inv(s)
        distance = float(innovation @ s_inverse @ innovation)
        if distance > self.threshold(source.size):
            return UpdateInfo(innovation, distance, True)
        gain = self.P @ h.T @ s_inverse
        self.x = self.x + gain @ innovation
        i_kh = np.eye(N) - gain @ h
        self.P = i_kh @ self.P @ i_kh.T + gain @ r @ gain.T
        self._finish()
        return UpdateInfo(innovation, distance, False)

    def _hold(self):
        """In two_d_mode the height, roll, pitch and their rates stay at zero."""
        self.x[self.held] = 0.0
        self.P[self.held, :] = 0.0
        self.P[:, self.held] = 0.0

    def _finish(self):
        """Wrap, symmetrise and hold, and start again what is no longer a number or of use."""
        if not np.all(np.isfinite(self.x)):
            self.x = np.where(np.isfinite(self.x), self.x, 0.0)
            self.P = self.p0.copy()
            self.resets += 1
        self.x[list(ANGLES)] = wrap(self.x[list(ANGLES)])
        self.P = symmetric(self.P)
        if not np.all(np.isfinite(self.P)) or np.trace(self.P) > self.max_trace:
            self.P = self.p0.copy()
            self.resets += 1
        self._hold()
