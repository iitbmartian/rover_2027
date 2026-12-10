"""A rough slope gain from the tuner's common mode drive fit, as a start for the calibration."""

from rover_drive_control.dynamic.load.vector3 import G


class SlopeGain:
    """A slope phi decelerates the rover like g sin(phi), and the fit's first acceleration per duty
    is K / tau, so k_slope = g tau / (r K): mass, torque constant and gear cancel. Valid only for a
    fit with the wheels carrying the rover; in Unity ten fits gave 0.37 to 0.76 for a true 0.55.

    Example:
        k, why = SlopeGain.from_fit(K=5.3, tau=0.026, wheel_radius=0.15, ts=0.01)
    """

    @staticmethod
    def from_fit(k_gain, tau, wheel_radius, ts=0.0):
        """(k_slope or None, why)."""
        if not (k_gain > 0.0 and tau > 0.0 and wheel_radius > 0.0):
            return None, "no usable fit (K, tau > 0 needed)"
        if ts > 0.0 and tau < 2.0 * ts:
            return None, f"tau {tau:.3f} s is under 2 samples: acceleration gain not resolved"
        rough = "rough (+/- 40 %): refine with the parked calibration"
        return G * tau / (wheel_radius * k_gain), rough
