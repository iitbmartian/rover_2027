"""Signal helpers of the fit: resampling, delay, lag, rates and sample-and-hold detection."""

import numpy as np
from scipy.signal import lfilter


class Signals:
    """Plain array functions. Holds no state.

    Example:
        hold = Signals.hold_length(speeds)  # 5 for 20 Hz data sent at 100 Hz
    """

    @staticmethod
    def resample(t_src, x_src, t_grid):
        """Zero order hold of (t_src, x_src) onto t_grid; earlier points take the first value."""
        t_src = np.asarray(t_src, float)
        x_src = np.asarray(x_src, float)
        idx = np.searchsorted(t_src, t_grid, side="right") - 1
        return x_src[np.clip(idx, 0, len(x_src) - 1)]

    @staticmethod
    def grid(t_u, t_y, ts):
        t0, t1 = max(t_u[0], t_y[0]), min(t_u[-1], t_y[-1])
        if t1 - t0 < 10 * ts:
            raise ValueError("u and y logs barely overlap")
        return np.arange(t0, t1, ts)

    @staticmethod
    def delay(x, d):
        if d <= 0:
            return x
        return np.concatenate([np.full(d, x[0]), x[:-d]])

    @staticmethod
    def lag(x, a):
        """Unit gain first order lag timed as the model: out[k+1] = a out[k] + (1-a) x[k]."""
        return lfilter([0.0, 1.0 - a], [1.0, -a], x)

    @staticmethod
    def smooth_rate(y, ts, width=5):
        """Rate from positions: central difference, then a moving average (staircase safe)."""
        g = np.gradient(y, ts)
        if width > 1 and len(g) > width:
            g = np.convolve(g, np.ones(width) / width, mode="same")
        return g

    @staticmethod
    def hold_length(x, min_frac=0.5):
        """Typical number of samples a value is held, 1 when fresh every sample."""
        x = np.asarray(x, float)
        same = np.abs(np.diff(x)) < 1e-12
        if len(same) == 0 or np.mean(same) < min_frac:
            return 1
        change = np.flatnonzero(~same)
        if len(change) < 3:
            return 1
        return max(1, int(round(float(np.median(np.diff(change))))))

    @staticmethod
    def centred_mean(x, width):
        if width <= 1:
            return np.asarray(x, float)
        pad = width // 2
        xp = np.pad(np.asarray(x, float), (pad, width - 1 - pad), mode="edge")
        return np.convolve(xp, np.ones(width) / width, mode="valid")
