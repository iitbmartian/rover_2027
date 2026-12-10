"""A motor's current from its duty and speed, and the current its heat allows."""

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class MotorElectrics:
    """One motor at its joint, from rover_description's config/rover_motors.yaml.

    Example:
        >>> MotorElectrics(24.0, 0.4, 0.0119, 377.2).current(0.5, 0.0)
        30.0
    """

    v_bus: float  # V
    resistance: float  # ohm
    ke: float  # V s/rad at the motor shaft
    gear_ratio: float  # motor turns per joint turn

    def current(self, u, w):
        """A, signed, at duty u and joint speed w rad/s."""
        return (u * self.v_bus - self.ke * self.gear_ratio * w) / self.resistance

    def duty_window(self, i_lim, w):
        """(low, high) duty that keeps |current| <= i_lim at speed w, always holding 0."""
        e = self.ke * self.gear_ratio * w
        low = (-i_lim * self.resistance + e) / self.v_bus
        high = (i_lim * self.resistance + e) / self.v_bus
        return min(low, 0.0), max(high, 0.0)


class HeatBarrier:
    """The allowed |current| at heat h (1 = the continuous rating held for long).

    With the thermal model dh/dt = ((i / i_cont)^2 - h) / tau_th and the barrier 1 - h >= 0 decaying
    no faster than alpha_h, i^2 <= i_cont^2 (h + alpha_h tau_th (1 - h)). With
    alpha_h tau_th = (i_peak / i_cont)^2 that is i_peak cold, i_cont at h = 1, and less when over
    budget, so a motor held hot cools down.
    """

    @staticmethod
    def limit(s, h):
        k = (s.i_peak / s.i_cont) ** 2
        return s.i_cont * math.sqrt(max(0.0, h + k * (1.0 - h)))

    @staticmethod
    def heat(s, h, i_abs, dt):
        """The heat after dt at |current| i_abs."""
        if s.tau_th > 0.0:
            h += dt / s.tau_th * ((i_abs / s.i_cont) ** 2 - h)
        return h
