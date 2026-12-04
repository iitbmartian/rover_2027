"""Sage-Husa adaptive estimation of the measurement noise R and the process noise Q.

With the innovation e = z - h(x-), the gain K and the weight d_k = (1 - b) / (1 - b^(k+1)) of the
newest evidence, b the forgetting factor:

    R_k = (1 - d_k) R_{k-1} + d_k (e e^T - H P- H^T)
    Q_k = (1 - d_k) Q_{k-1} + d_k (K e e^T K^T + P+ - F P+_{k-1} F^T)

Both subtract a covariance, so the raw estimate can be negative or not symmetric. Every estimate
goes through safeguards before it is used: only the diagonal is taken by default, each element may
move by a bounded factor per update, and R and Q are held within a factor of where they started and
above a floor, so they stay positive definite and cannot drift apart from each other. Nothing
adapts during warm-up, after a refused update, or on a gap in the data.
"""

from dataclasses import dataclass

import numpy as np

from rover_aekf.ekf_core import symmetric


@dataclass(frozen=True)
class Adaptation:
    forgetting: float = 0.98  # b, 0 < b < 1
    adapt_r: bool = True
    adapt_q: bool = True
    diagonal_only: bool = True
    warmup_updates: int = 20  # per quantity, before it starts to change
    max_change_ratio: float = 1.5  # per update, of each diagonal element (1 stops adaptation)
    r_ratio_bound: float = (
        100.0  # R stays within [R0 / bound, R0 * bound], in each diagonal element
    )
    r_floor: float = 1e-6
    q_ratio_bound: float = 10.0  # Q stays within [Q0 / bound, Q0 * bound], in each diagonal element
    q_floor: float = 1e-6  # smallest Q per second
    max_dt: float = 1.0  # s, a longer gap in the data freezes the adaptation of that update


def weight(forgetting, count):
    """d_k, the weight of the newest evidence after `count` earlier ones."""
    return (1.0 - forgetting) / (1.0 - forgetting ** (count + 1))


def condition(estimate, previous, low, high, ratio, diagonal_only):
    """The estimate held to safe values, or `previous` when it is not finite.

    Each diagonal element moves by at most `ratio` from `previous` and stays within [low, high].
    With diagonal_only the off-diagonal terms are dropped, otherwise they are kept and the
    eigenvalues are held above the smallest `low`, so that the result is positive definite.
    """
    if not np.all(np.isfinite(estimate)):
        return previous
    estimate = symmetric(estimate)
    own = np.diag(previous)
    diagonal = np.clip(np.clip(np.diag(estimate), own / ratio, own * ratio), low, high)
    if diagonal_only:
        return np.diag(diagonal)
    out = estimate.copy()
    np.fill_diagonal(out, diagonal)
    values, vectors = np.linalg.eigh(out)
    return symmetric((vectors * np.maximum(values, np.min(low))) @ vectors.T)


class SageHusa:
    def __init__(self, settings=None):
        self.settings = settings or Adaptation()
        s = self.settings
        if not 0.0 < s.forgetting < 1.0:
            raise ValueError(f"forgetting must be between 0 and 1, got {s.forgetting}")
        self.r_count = {}  # source name -> adaptations done
        self.q_count = 0

    def adapt_r(self, info, r, r0):
        """The new R of info.source after a correction, `r` itself when nothing may change."""
        s = self.settings
        count = self.r_count.get(info.source.name, 0)
        self.r_count[info.source.name] = count + 1
        if not s.adapt_r or count < s.warmup_updates:
            return r
        h = info.source.selection
        raw_innovation = np.outer(info.innovation, info.innovation)
        d = weight(s.forgetting, count)
        estimate = (1.0 - d) * r + d * (raw_innovation - h @ info.prior @ h.T)
        own = np.diag(r0)
        low = np.maximum(own / s.r_ratio_bound, s.r_floor)
        return condition(
            estimate, r, low, own * s.r_ratio_bound, s.max_change_ratio, s.diagonal_only
        )

    def adapt_q(self, info, f, previous_posterior, q_step, dt, q0_step):
        """The new process noise of the step (12 values), `q_step` itself when nothing may change.

        q0_step is the noise the filter started with. An element that is zero, a state held in
        two_d_mode, stays zero. R and Q cannot both be found from the innovations alone, a Q that
        grows explains the noise that R then no longer needs, so Q is held near its start.
        """
        s = self.settings
        count = self.q_count
        self.q_count += 1
        if not s.adapt_q or count < s.warmup_updates or not 0.0 < dt <= s.max_dt:
            return q_step
        active = q_step > 0.0
        k, e = info.gain, info.innovation
        evidence = k @ np.outer(e, e) @ k.T + info.posterior - f @ previous_posterior @ f.T
        d = weight(s.forgetting, count)
        estimate = (1.0 - d) * np.diag(q_step) + d * evidence
        out = condition(
            estimate[np.ix_(active, active)],
            np.diag(q_step[active]),
            np.maximum(q0_step[active] / s.q_ratio_bound, s.q_floor * dt),
            q0_step[active] * s.q_ratio_bound,
            s.max_change_ratio,
            True,
        )
        new = np.zeros_like(q_step)
        new[active] = np.diag(out)
        return new
