"""The small plant model the tuner fits: a first order lag and a pure delay on duty -> rate.

    fopdt (drive):        y = wheel speed           y[k+1] = a y[k] + (1-a) K (u[k-d] - f s[k])
    integrating (steer):  y = angle, w = its rate   w[k+1] = a w[k] + (1-a) K (u[k-d] - f s[k])
                                                    y[k+1] = y[k] + Ts w[k]
a = exp(-Ts/tau), K rad/s per unit duty, d the delay in samples, f the Coulomb friction as duty,
s = tanh(rate / friction_eps).
"""

import math
from dataclasses import asdict, dataclass

import numpy as np


@dataclass
class PlantModel:
    kind: str  # "fopdt" or "integrating"
    K: float  # noqa: N815, rad/s per unit duty
    tau: float  # s, lag
    theta: float  # s, pure delay = delay_steps * Ts
    friction: float  # duty
    Ts: float  # noqa: N815, s, sample time of the fit
    friction_eps: float = 0.05  # rad/s, smooth sign width of the fit
    hold: int = 1  # sample and hold length of the feedback, samples
    r2: float = float("nan")  # held out (blocked cross validation)
    r2_train: float = float("nan")
    cond: float = float("nan")  # condition number of the normalised regressors
    rms_resid: float = float("nan")
    n: int = 0

    @property
    def delay_steps(self):
        return int(round(self.theta / self.Ts))

    @property
    def a(self):
        return math.exp(-self.Ts / max(self.tau, 1e-9))

    def scaled(self, k_scale=1.0, extra_delay_steps=0, tau_scale=1.0):
        """A perturbed copy, for the robustness checks."""
        m = PlantModel(**asdict(self))
        m.K *= k_scale
        m.tau *= tau_scale
        m.theta = (self.delay_steps + extra_delay_steps) * self.Ts
        return m

    def to_dict(self):
        return {
            k: (float(v) if isinstance(v, (float, np.floating)) else v)
            for k, v in asdict(self).items()
        }

    def simulate(self, u, y0=0.0, rate0=0.0):
        """The model's output from u alone."""
        u = np.asarray(u, float)
        a, d = self.a, self.delay_steps
        w, y = rate0, y0
        out = np.empty(len(u))
        for k in range(len(u)):
            out[k] = y
            uk = u[k - d] if k - d >= 0 else u[0]
            push = uk - self.friction * math.tanh(w / self.friction_eps)
            w_next = a * w + (1 - a) * self.K * push
            y = y + self.Ts * w if self.kind == "integrating" else w_next
            w = w_next
        return out
