"""Forward kinematics: the body motion that the four wheels show."""

import math

import numpy as np


class BodyFit:
    """Least squares fit of the body motion. Holds no state.

    Example:
        vx, vy, omega = BodyFit.solve(geometry, angles, wheel_speeds)
    """

    @staticmethod
    def solve(geometry, angles, wheel_speeds):
        """(vx m/s, vy m/s, omega rad/s) from angles (rad) and wheel speeds (rad/s)."""
        rows, rhs = [], []
        for station, angle, speed in zip(geometry.stations, angles, wheel_speeds, strict=True):
            v = speed * geometry.wheel_radius
            rows.append([1.0, 0.0, -station.y])
            rhs.append(v * math.cos(angle))
            rows.append([0.0, 1.0, station.x])
            rhs.append(v * math.sin(angle))
        solution, *_ = np.linalg.lstsq(np.asarray(rows), np.asarray(rhs), rcond=None)
        return float(solution[0]), float(solution[1]), float(solution[2])
