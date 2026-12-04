"""The adaptive laws of Akhlaghi, Zhou and Huang, "Adaptive Adjustment of Noise Covariance in Kalman
Filter for Dynamic State Estimation" (arXiv 1702.00884), Eq. 11 and Eq. 15.

With the innovation d = z - h(x-), the residual e = z - h(x+), the gain K and the constant alpha
(0.3 in the paper):

    R_k = alpha R_{k-1} + (1 - alpha) (e e^T + H P- H^T)
    Q_k = alpha Q_{k-1} + (1 - alpha) (K d d^T K^T)

Both are sums of positive semi-definite terms, so nothing is subtracted. The order of
the paper (its Fig. 1) is kept: predict with Q_{k-1}, correct with R_{k-1}, then update R and Q.

Two things the paper leaves open, both settings of `adaptation`:
- K d d^T K^T has low rank and is small when the filter is right, so Q falls and the filter stops
  listening: the law runs after every accepted measurement, five or six per time step, and with 0 Q
  was at its floor within a second. `q_min_ratio` keeps each Q above that fraction of where it
  started, and 0 gives the law exactly as written.
- The same holds for R. A state a sensor always reads as 0 (the wheel vz) has a residual of 0, R
  falls towards 0, the filter trusts that sensor without limit and S becomes singular.
  `r_min_ratio` holds R above that fraction of its start, and 0 is the paper.
- Fig. 1 of the paper draws R_k before the gain, which needs the posterior: the gain uses R_{k-1}.
Only the two laws are taken from the paper, the rover model is the one of rover_aekf.
"""

from dataclasses import dataclass

import numpy as np

from rover_aekf_paper.ekf_core import symmetric


@dataclass(frozen=True)
class Adaptation:
    alpha: float = 0.3  # weight of the old value, 0 <= alpha < 1 (the paper uses 0.3)
    adapt_r: bool = True
    adapt_q: bool = True
    diagonal_only: bool = True  # keep only the variances, false keeps the covariances
    r_min_ratio: float = 0.01  # R stays above this fraction of its start, 0 is the paper
    q_min_ratio: float = (
        0.1  # Q stays above this fraction of its start in each element, 0 is the paper
    )
    max_dt: float = 1.0  # s, a longer gap in the data freezes the adaptation of that update


def hold(estimate, previous, floor, diagonal_only):
    """The estimate held above `floor` (a number or one per diagonal element), or `previous`."""
    if not np.all(np.isfinite(estimate)):
        return previous
    estimate = symmetric(estimate)
    if diagonal_only:
        return np.diag(np.maximum(np.diag(estimate), floor))
    values, vectors = np.linalg.eigh(estimate)
    return symmetric((vectors * np.maximum(values, max(np.min(floor), 0.0))) @ vectors.T)


class PaperLaw:
    def __init__(self, settings=None):
        self.settings = settings or Adaptation()
        if not 0.0 <= self.settings.alpha < 1.0:
            raise ValueError(f"alpha must be from 0 to below 1, got {self.settings.alpha}")

    def adapt_r(self, info, r, r0):
        """Eq. 11, the new R of info.source, `r` itself when nothing may change."""
        s = self.settings
        if not s.adapt_r or info.residual is None:
            return r
        h = info.source.selection
        estimate = s.alpha * r + (1.0 - s.alpha) * (
            np.outer(info.residual, info.residual) + h @ info.prior @ h.T
        )
        return hold(estimate, r, s.r_min_ratio * np.diag(r0), s.diagonal_only)

    def adapt_q(self, info, f, previous_posterior, q_step, dt, q0_step):
        """Eq. 15, the new process noise of the step (12 values), `q_step` when nothing may change.

        q0_step is the noise the filter started with. A state whose noise is zero (held in
        two_d_mode) stays zero.
        """
        s = self.settings
        if not s.adapt_q or not 0.0 < dt <= s.max_dt:
            return q_step
        active = q_step > 0.0
        k, d = info.gain, info.innovation
        estimate = s.alpha * np.diag(q_step) + (1.0 - s.alpha) * (k @ np.outer(d, d) @ k.T)
        out = hold(
            estimate[np.ix_(active, active)],
            np.diag(q_step[active]),
            s.q_min_ratio * q0_step[active],
            True,
        )
        new = np.zeros_like(q_step)
        new[active] = np.diag(out)
        return new
