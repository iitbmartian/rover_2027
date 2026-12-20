"""The timing of a path through joint angles. No ROS."""

import math
from dataclasses import dataclass

import numpy as np

SMALL = 1e-12  # keeps a division away from zero where a joint stands still


@dataclass(frozen=True)
class PathLimits:
    """The largest speed and acceleration of each column of a path, rest to rest."""

    speeds: tuple
    accelerations: tuple


class Trajectory:
    """A path from rest to rest, as fast as the limits allow.

    Waypoint i is at path parameter u = i. The speed du/dt at each waypoint is cut by the speed
    limits and the bend of the path, then by the accelerations in a pass forward and one back.
    Between two waypoints the angles follow a cubic, so their speed has no steps.

    Args:
        path: one row of joint angles for each waypoint, at least three.
        limits: the PathLimits of the joints, then of the tool when `distance` is given.
        distance: m the tool has gone at each waypoint.

    Example:
        line = Trajectory.between((0.0,), (0.5,), PathLimits((0.1,), (0.3,)))
        angles, speeds = line.sample(1.2)
        line.duration
    """

    def __init__(self, path, limits, distance=None):
        self.path = np.asarray(path, dtype=float)
        columns = self.path if distance is None else np.column_stack([self.path, distance])
        self._tangent = np.gradient(self.path, axis=0)
        self._rates = self._limited(
            np.diff(columns, axis=0), np.array(limits.speeds), np.array(limits.accelerations)
        )
        moved = bool(np.any(np.diff(self.path, axis=0)))
        steps = 2.0 / (self._rates[:-1] + self._rates[1:]) if moved else [0.0] * (len(path) - 1)
        self._times = np.concatenate([[0.0], np.cumsum(steps)])
        self.duration = float(self._times[-1])

    @classmethod
    def between(cls, start, end, limits, waypoints=101):
        """All joints start and arrive together on a straight line through the joint angles."""
        return cls(np.linspace(start, end, waypoints), limits)

    @staticmethod
    def _limited(steps, speeds, accelerations):
        """du/dt at each waypoint."""
        slope = np.maximum(np.abs(steps), SMALL)
        steepest = np.maximum(np.vstack([slope[:1], slope]), np.vstack([slope, slope[-1:]]))
        bend = np.full_like(steepest, SMALL)
        bend[1:-1] = np.maximum(np.abs(np.diff(steps, axis=0)), SMALL)
        # half of the acceleration is for the bend of the path, half for going faster and slower
        rates = np.minimum(
            (speeds / steepest).min(axis=1), np.sqrt(accelerations / (2.0 * bend)).min(axis=1)
        )
        gain = (accelerations / slope).min(axis=1)  # 2 * a / 2, per segment
        rates[0] = rates[-1] = 0.0
        for i in range(len(gain)):
            rates[i + 1] = min(rates[i + 1], math.sqrt(rates[i] ** 2 + gain[i]))
        for i in reversed(range(len(gain))):
            rates[i] = min(rates[i], math.sqrt(rates[i + 1] ** 2 + gain[i]))
        return rates

    def sample(self, t):
        """(angles, speeds) t seconds after the start: lists, one value for each joint."""
        if t >= self.duration:
            return self.path[-1].tolist(), [0.0] * self.path.shape[1]
        t = max(t, 0.0)
        i = min(int(np.searchsorted(self._times, t, side="right")) - 1, len(self.path) - 2)
        since, span = t - self._times[i], self._times[i + 1] - self._times[i]
        gain = (self._rates[i + 1] - self._rates[i]) / span
        u = min(self._rates[i] * since + 0.5 * gain * since**2, 1.0)
        rate = self._rates[i] + gain * since
        start, end, out, into = (*self.path[i : i + 2], *self._tangent[i : i + 2])
        square, cube = 3.0 * (end - start) - 2.0 * out - into, 2.0 * (start - end) + out + into
        angles = start + u * (out + u * (square + u * cube))
        speeds = (out + u * (2.0 * square + u * 3.0 * cube)) * rate
        return angles.tolist(), speeds.tolist()
