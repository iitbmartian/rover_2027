"""The calibration values that recorded samples of one motor give."""

import math

from rover_drive_control.bench.sample_recorder import COUNT_RANGE, MAGNET_COUNTS, Motion

MIN_MOTION = 50  # counts a sensor has to move for its direction or scale to be read


class FitError(ValueError):
    """The samples cannot give the value; the message says what is missing."""


class CalibrationFit:
    """Fits from the raw samples of one motor.

    Example:
        fit = CalibrationFit(samples)
        magnet_sign, quad_sign = fit.signs(command=1)   # of a run with a positive duty
        zero = fit.zero(magnet_sign)                    # of samples at the marked straight pose
    """

    def __init__(self, samples):
        self._samples = list(samples)

    def _moved(self, name, span):
        moved = Motion.moved([getattr(s, name) for s in self._samples], span)
        if moved is None or abs(moved) < MIN_MOTION:
            raise FitError(f"the {name} moved less than {MIN_MOTION} counts")
        return moved

    def signs(self, command):
        """(magnet_sign, quad_sign): 1 when a sensor counts up with a positive command."""
        way = 1 if command > 0 else -1
        magnet = self._moved("magnet", MAGNET_COUNTS)
        quad = self._moved("encoder", COUNT_RANGE)
        return (way if magnet > 0 else -way), (way if quad > 0 else -way)

    def quad_sign(self, command):
        """For the drive, which has no magnet."""
        way = 1 if command > 0 else -1
        return way if self._moved("encoder", COUNT_RANGE) > 0 else -way

    def counts_per_turn(self, turns):
        """Quadrature counts of one output turn, from a run over a known number of turns."""
        if not turns > 0:
            raise FitError("turns must be above 0")
        return abs(self._moved("encoder", COUNT_RANGE)) / turns

    def zero(self, magnet_sign):
        """magnet_zero of the pose the samples were taken at, the circular mean of the readings."""
        angles = [
            s.magnet * 2 * math.pi / MAGNET_COUNTS for s in self._samples if math.isfinite(s.magnet)
        ]
        if not angles:
            raise FitError("no magnet reading")
        mean = math.atan2(sum(map(math.sin, angles)), sum(map(math.cos, angles)))
        return (magnet_sign * round(mean * MAGNET_COUNTS / (2 * math.pi))) % MAGNET_COUNTS

    def relative_offset(self, magnet_sign, quad_sign, counts_per_turn):
        """Turns the magnet moved more than the quadrature over the samples."""
        magnet = magnet_sign * self._moved("magnet", MAGNET_COUNTS) / MAGNET_COUNTS
        return magnet - quad_sign * self._moved("encoder", COUNT_RANGE) / counts_per_turn

    def current_offset(self):
        """The mean current, for samples taken at rest."""
        current = [s.current for s in self._samples if math.isfinite(s.current)]
        if not current:
            raise FitError("no current reading")
        return sum(current) / len(current)
