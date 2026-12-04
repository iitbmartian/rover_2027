"""A grid (histogram) Bayes filter over x, y and yaw. No ROS, no clock, time is passed in.

The belief is an array [yaw, y, x] that sums to 1, over a window of the world that follows the
rover, so a position that drifts without end never leaves it. Cell (i, j) of slice k has its centre
at (origin_x + j res, origin_y + i res), slice k is the yaw k * 2 pi / bins.

- predict: every yaw slice is moved by the rotated velocity times dt and the process noise is
  a Gaussian blur. A move smaller than a cell is not applied by interpolation, which would blur the
  belief by itself and far more than the real noise, it is collected and applied once it is a whole
  cell. The same holds for the blur. The error of the mean is below half a cell and does not grow.
- correct: the belief is multiplied by the likelihood p(z | x) of the measurement and normalized.
  Only a position and a yaw measurement exist. A velocity measurement has no likelihood over the
  state, it is the input of predict, so with no position or yaw measurement the belief only spreads.
- guards: a belief that is not finite or has lost all its mass starts again from a wide prior around
  the last mean, the mass that leaves the window is counted, and the window is re-centred.
"""

from dataclasses import dataclass

import numpy as np
from scipy.ndimage import gaussian_filter

TWO_PI = 2.0 * np.pi
MIN_MASS = 1e-12
MIN_BLUR = 0.4  # cells, the blur is applied once the collected spread reaches this


@dataclass(frozen=True)
class GridSettings:
    resolution: float = 0.1  # m per cell
    half_size: float = 4.0  # m, the window is 2 half_size wide
    yaw_bins: int = 36
    position_noise: float = 0.05  # m per sqrt(s), of the model, on top of the velocity noise
    yaw_noise: float = 0.02  # rad per sqrt(s)
    start_position_sigma: float = 0.05  # m
    start_yaw_sigma: float = 0.05  # rad
    recenter_fraction: float = 0.5  # of half_size, how far the mean may go before the window moves
    reset_sigma: float = 1.0  # m, of the prior after a reset
    likelihood_floor: float = (
        1e-3  # share of a flat likelihood mixed in, so an outlier cannot kill the belief
    )


def wrap(angle):
    return (np.asarray(angle) + np.pi) % TWO_PI - np.pi


def shift_cells(a, dy, dx):
    """a moved by whole cells on its last two axes, what leaves is dropped, what enters is 0."""
    out = np.zeros_like(a)
    h, w = a.shape[-2:]
    if abs(dy) >= h or abs(dx) >= w:
        return out
    ys, yd = (slice(0, h - dy), slice(dy, h)) if dy >= 0 else (slice(-dy, h), slice(0, h + dy))
    xs, xd = (slice(0, w - dx), slice(dx, w)) if dx >= 0 else (slice(-dx, w), slice(0, w + dx))
    out[..., yd, xd] = a[..., ys, xs]
    return out


class HistogramFilter:
    def __init__(self, settings=None, x=0.0, y=0.0, yaw=0.0):
        self.s = settings or GridSettings()
        s = self.s
        if s.resolution <= 0 or s.half_size < 4 * s.resolution or s.yaw_bins < 4:
            raise ValueError(
                "the grid needs a resolution above 0, a window of 8 cells and 4 yaw bins"
            )
        self.cells = int(round(2.0 * s.half_size / s.resolution))
        self.yaw_step = TWO_PI / s.yaw_bins
        self.yaws = np.arange(s.yaw_bins) * self.yaw_step - np.pi
        self.mass_lost = 0.0  # summed over the steps, as a share of the belief
        self.resets = 0
        self.corrections = 0
        self.skipped = 0
        self._start(x, y, yaw, s.start_position_sigma, s.start_yaw_sigma)

    # --- the grid -----------------------------------------------------------------------------
    def _axes(self):
        r = self.s.resolution
        return self.origin_x + r * np.arange(self.cells), self.origin_y + r * np.arange(self.cells)

    def _start(self, x, y, yaw, sigma, yaw_sigma):
        """A Gaussian belief around (x, y, yaw), in a window centred on x, y."""
        r = self.s.resolution
        self.origin_x = x - r * (self.cells // 2)
        self.origin_y = y - r * (self.cells // 2)
        self.acc = np.zeros((self.s.yaw_bins, 2))  # per slice, the move not yet applied, in metres
        self.yaw_acc = 0.0  # the yaw move not yet applied
        self.blur_var = np.zeros(2)  # m^2 and rad^2 not yet applied
        gx, gy = self._axes()
        px = np.exp(-0.5 * ((gx - x) / max(sigma, r / 2)) ** 2)
        py = np.exp(-0.5 * ((gy - y) / max(sigma, r / 2)) ** 2)
        pyaw = np.exp(-0.5 * (wrap(self.yaws - yaw) / max(yaw_sigma, self.yaw_step / 2)) ** 2)
        self.belief = pyaw[:, None, None] * py[None, :, None] * px[None, None, :]
        self.belief /= self.belief.sum()

    # --- predict ------------------------------------------------------------------------------
    def predict(self, vx, vy, wz, dt, var_velocity=0.0, var_rate=0.0):
        """Move the belief by the body velocity (vx, vy, wz) for dt seconds.

        var_velocity and var_rate are the variances of the velocity measurement, they spread the
        belief like the noise of the model does.
        """
        s = self.s
        if not (0.0 < dt < np.inf) or not np.all(np.isfinite([vx, vy, wz])):
            self.skipped += 1
            return False
        c, n = np.cos(self.yaws), np.sin(self.yaws)
        self.acc += np.stack([(c * vx - n * vy) * dt, (n * vx + c * vy) * dt], axis=1)
        cells = np.rint(self.acc / s.resolution).astype(int)
        self.acc -= cells * s.resolution
        moved = np.empty_like(self.belief)
        for k in range(s.yaw_bins):
            moved[k] = shift_cells(self.belief[k], cells[k, 1], cells[k, 0])
        self.yaw_acc += wz * dt
        turn = int(np.rint(self.yaw_acc / self.yaw_step))
        self.yaw_acc -= turn * self.yaw_step
        self.belief = np.roll(moved, turn, axis=0)
        position_var = s.position_noise**2 * dt + max(var_velocity, 0.0) * dt**2
        yaw_var = s.yaw_noise**2 * dt + max(var_rate, 0.0) * dt**2
        self.blur_var += (position_var, yaw_var)
        self._blur()
        self._normalize()
        self._recenter()
        return True

    def _blur(self):
        """Blur by the collected process noise, on each axis that has collected enough to show."""
        r = self.s.resolution
        position = np.sqrt(self.blur_var[0]) / r
        yaw = np.sqrt(self.blur_var[1]) / self.yaw_step
        use_position, use_yaw = position >= MIN_BLUR, yaw >= MIN_BLUR
        if not (use_position or use_yaw):
            return
        sigma = (
            yaw if use_yaw else 0.0,
            position if use_position else 0.0,
            position if use_position else 0.0,
        )
        self.belief = gaussian_filter(self.belief, sigma, mode=["wrap", "constant", "constant"])
        if use_position:
            self.blur_var[0] = 0.0
        if use_yaw:
            self.blur_var[1] = 0.0

    # --- correct ------------------------------------------------------------------------------
    def correct_position(self, x, y, var_x, var_y):
        """Multiply by the Gaussian likelihood of a position measurement."""
        if not self._usable(x, y, var_x, var_y):
            return False
        gx, gy = self._axes()
        lx = np.exp(-0.5 * (gx - x) ** 2 / var_x)
        ly = np.exp(-0.5 * (gy - y) ** 2 / var_y)
        return self._multiply(ly[None, :, None] * lx[None, None, :])

    def correct_yaw(self, yaw, var):
        """Multiply by the Gaussian likelihood of a yaw measurement, wrapped."""
        if not self._usable(yaw, 0.0, var, 1.0):
            return False
        return self._multiply(np.exp(-0.5 * wrap(self.yaws - yaw) ** 2 / var)[:, None, None])

    @staticmethod
    def _usable(a, b, var_a, var_b):
        return bool(np.all(np.isfinite([a, b, var_a, var_b])) and var_a > 0 and var_b > 0)

    def _multiply(self, likelihood):
        """Bayes: belief * likelihood, with a flat share so an outlier cannot remove the belief."""
        likelihood = likelihood / max(likelihood.max(), MIN_MASS)
        floor = self.s.likelihood_floor
        self.belief = self.belief * ((1.0 - floor) * likelihood + floor)
        self.corrections += 1
        self._normalize(count_loss=False)
        return True

    # --- guards -------------------------------------------------------------------------------
    def _normalize(self, count_loss=True):
        total = float(self.belief.sum())
        if not np.isfinite(total) or total < MIN_MASS:
            self._reset()
            return
        if count_loss:
            self.mass_lost += max(0.0, 1.0 - total)
        self.belief /= total

    def _reset(self):
        """A wide prior around the last mean, when the belief is lost."""
        x, y, yaw, _ = self._moments_safe()
        self.resets += 1
        self._start(x, y, yaw, self.s.reset_sigma, 1.0)

    def _moments_safe(self):
        try:
            if np.all(np.isfinite(self.belief)) and self.belief.sum() > 0:
                return self.mean()
        except FloatingPointError:
            pass
        return self.origin_x + self.s.half_size, self.origin_y + self.s.half_size, 0.0, None

    def _recenter(self):
        """Move the window by whole cells when the mean has gone far from its middle."""
        x, y, _, _ = self.mean()
        r, s = self.s.resolution, self.s
        mid_x = self.origin_x + r * (self.cells // 2)
        mid_y = self.origin_y + r * (self.cells // 2)
        dx = (
            int(np.rint((x - mid_x) / r))
            if abs(x - mid_x) > s.recenter_fraction * s.half_size
            else 0
        )
        dy = (
            int(np.rint((y - mid_y) / r))
            if abs(y - mid_y) > s.recenter_fraction * s.half_size
            else 0
        )
        if dx or dy:
            self.belief = shift_cells(self.belief, -dy, -dx)
            self.origin_x += dx * r
            self.origin_y += dy * r
            self._normalize()

    # --- the estimate -------------------------------------------------------------------------
    def mean(self):
        """(x, y, yaw, p): the mean position, the circular mean of the yaw and the marginals."""
        gx, gy = self._axes()
        p_xy = self.belief.sum(axis=0)
        p_yaw = self.belief.sum(axis=(1, 2))
        x = float(p_xy.sum(axis=0) @ gx)
        y = float(p_xy.sum(axis=1) @ gy)
        yaw = float(np.arctan2(p_yaw @ np.sin(self.yaws), p_yaw @ np.cos(self.yaws)))
        return x, y, yaw, (p_xy, p_yaw)

    def covariance(self):
        """The 3 x 3 covariance of (x, y, yaw), the yaw as the deviation from its circular mean."""
        x, y, yaw, (p_xy, p_yaw) = self.mean()
        gx, gy = self._axes()
        dx, dy = gx - x, gy - y
        dyaw = wrap(self.yaws - yaw)
        pj = self.belief  # [yaw, y, x]
        cxx = float(p_xy.sum(axis=0) @ dx**2)
        cyy = float(p_xy.sum(axis=1) @ dy**2)
        cxy = float(dy @ p_xy @ dx)
        cyaw = float(p_yaw @ dyaw**2)
        cx_yaw = float(np.einsum("kij,k,j->", pj, dyaw, dx))
        cy_yaw = float(np.einsum("kij,k,i->", pj, dyaw, dy))
        return np.array([[cxx, cxy, cx_yaw], [cxy, cyy, cy_yaw], [cx_yaw, cy_yaw, cyaw]])

    def marginal(self):
        """The belief summed over the yaw, [y, x], and the (x, y) of its first cell."""
        return self.belief.sum(axis=0), self.origin_x, self.origin_y
