"""The harmonics of a steering magnet, fitted from samples of the wheel turned end to end.

The quadrature count says where the wheel is. The magnet lags a little, the other way for each
direction of turning, so every degree is the mean of the two directions' medians.
"""

from dataclasses import dataclass

import numpy as np
from rover_drive_control.calibration.harmonic_correction import HarmonicCorrection

from rover_drive_calibration.fits.calibration_fit import FitError
from rover_drive_calibration.samples.sample_recorder import COUNT_RANGE, MAGNET_COUNTS

DEG = MAGNET_COUNTS / 360.0  # magnet counts of a degree
MIN_SAMPLES = 100
MIN_COVERAGE = 200  # degrees of the magnet that were seen
MIN_HELD_OUT = 50  # degrees seen in the last part, for the check on data not fitted
TRAINED = 0.7  # the part of the samples that check fits
WINDOW = 25  # samples over which both sensors' movement is compared
MOVING = 5.0  # deg/s
MAX_ERROR = 45.0  # degrees; more is no magnet error
FULL_TURN = 350.0  # degrees of travel without an end


@dataclass(frozen=True)
class HarmonicResult:
    """The fit, in degrees. Arrays hold one value per magnet degree seen, by actual angle.

    actual is 0 in the middle of the travel and grows with the magnet's reading.
    """

    correction: HarmonicCorrection  # in counts
    raw: np.ndarray  # magnet reading, 0 to 360
    magnetic: np.ndarray  # magnet reading from the middle of the travel
    actual: np.ndarray  # of the quadrature
    function: np.ndarray  # the corrected magnet
    samples: np.ndarray
    travel: tuple  # (low, high) ends
    middle: float  # magnet reading in the middle of the travel, 0 to 360
    rms: float  # of function - actual
    held_out: float  # the same on the last samples, fitted without them; NaN: too few

    @property
    def worst(self):
        return float(np.max(np.abs(self.function - self.actual)))


class HarmonicFit:
    """Fits from the raw samples of a steering motor.

    Example:
        result = HarmonicFit(samples, counts_per_turn=16128.0).result()
        result.correction.a1, result.rms
    """

    def __init__(self, samples, counts_per_turn):
        known = [s for s in samples if np.isfinite(s.magnet) and np.isfinite(s.encoder)]
        if len(known) < MIN_SAMPLES:
            raise FitError(f"{len(known)} samples with magnet and quadrature, {MIN_SAMPLES} needed")
        self._raw = np.array([s.magnet for s in known], dtype=float)
        self._magnet = self._unwrapped(self._raw, MAGNET_COUNTS) / DEG
        encoder = self._unwrapped(np.array([s.encoder for s in known], dtype=float), COUNT_RANGE)
        self._quad = self._following(encoder * 360.0 / counts_per_turn)
        self._error = self._magnet - self._quad
        self._speed = self._speeds(np.array([s.t for s in known], dtype=float))
        self._degree = np.round(self._raw / DEG).astype(int) % 360

    def result(self):
        """The HarmonicResult; FitError says why there is none."""
        everything = np.ones(len(self._raw), dtype=bool)
        points = self._points(everything)
        if len(points) < MIN_COVERAGE:
            raise FitError(
                f"{len(points)} of 360 degrees were covered, {MIN_COVERAGE} needed: "
                "turn the wheel from end to end, with more --duty when it is slow"
            )
        low, high = self._travel()
        if high - low > FULL_TURN:
            raise FitError("the wheel went all the way round, so its travel has no middle")
        fit = self._solve(points)
        self._check_size(fit)
        held_out = self._held_out()
        return self._result(points, fit, low, high, held_out)

    # -- the signals ---------------------------------------------------------
    @staticmethod
    def _wrapped(degrees):
        return (np.asarray(degrees) + 180.0) % 360.0 - 180.0

    @staticmethod
    def _unwrapped(values, span):
        steps = (np.diff(values) + span / 2.0) % span - span / 2.0
        return values[0] + np.concatenate(([0.0], np.cumsum(steps)))

    def _following(self, quad):
        """The quadrature counting the magnet's way; FitError when it does not follow it."""
        start = np.arange(0, len(quad) - WINDOW, 5)
        turned = quad[start + WINDOW] - quad[start]
        magnet = self._magnet[start + WINDOW] - self._magnet[start]
        used = np.abs(turned) > 1.5
        if used.sum() < 40:
            raise FitError("the quadrature hardly moved: check its cable, or turn the wheel more")
        ratio = float(np.dot(magnet[used], turned[used]) / np.dot(turned[used], turned[used]))
        if not 0.8 <= abs(ratio) <= 1.25:
            raise FitError(
                f"the magnet moved {ratio:.2f} times what the quadrature did, 1 expected: "
                "check both sensors and quad_counts_per_turn"
            )
        return quad if ratio > 0 else -quad

    def _speeds(self, time):
        i = np.arange(len(time))
        low, high = np.maximum(i - 5, 0), np.minimum(i + 5, len(time) - 1)
        return (self._quad[high] - self._quad[low]) / np.maximum(time[high] - time[low], 1e-6)

    # -- one point per degree --------------------------------------------------
    def _points(self, used, least=3):
        """{degree: (error, samples)} of the samples taken while the wheel moved, at least this many
        of them in one direction."""
        used = used & (np.abs(self._speed) > MOVING)
        seen = {}
        for degree in range(360):
            here = used & (self._degree == degree)
            both = [self._error[here & (self._speed > 0)], self._error[here & (self._speed < 0)]]
            both = [float(np.median(v)) if len(v) >= least else np.nan for v in both]
            if not np.all(np.isnan(both)):
                seen[degree] = (*both, int(here.sum()))
        gaps = [f - b for f, b, _ in seen.values() if np.isfinite(f - b)]
        half = float(np.median(gaps)) / 2.0 if gaps else 0.0
        return {d: (self._between(f, b, half), n) for d, (f, b, n) in seen.items()}

    @staticmethod
    def _between(forward, back, half):
        """Without the lag: a degree seen in one direction loses the usual half gap."""
        if np.isnan(back):
            return forward - half
        if np.isnan(forward):
            return back + half
        return (forward + back) / 2.0

    @staticmethod
    def _basis(degrees):
        x = np.radians(degrees)
        return np.stack([np.cos(x), np.sin(x), np.cos(2 * x), np.sin(2 * x)], axis=1)

    def _solve(self, points):
        """[constant, a1, b1, a2, b2] in degrees."""
        degrees = np.array(list(points), dtype=float)
        terms = np.column_stack([np.ones(len(degrees)), self._basis(degrees)])
        return np.linalg.lstsq(terms, np.array([p[0] for p in points.values()]), rcond=None)[0]

    # -- the checks ------------------------------------------------------------
    def _check_size(self, fit):
        peak = float(np.max(np.abs(self._basis(np.arange(360.0)) @ fit[1:])))
        if peak > MAX_ERROR:
            raise FitError(f"an error of {peak:.0f} degrees is not believable")

    def _held_out(self):
        """The rms a fit of the first samples leaves on the last; FitError when it does not help."""
        first = np.arange(len(self._raw)) < int(TRAINED * len(self._raw))
        trained, last = self._points(first), self._points(~first, least=1)
        if len(trained) < MIN_COVERAGE or len(last) < MIN_HELD_OUT:
            return float("nan")
        errors = np.array([p[0] for p in last.values()])
        shape = self._basis(np.array(list(last), dtype=float)) @ self._solve(trained)[1:]
        before, after = float(np.std(errors)), float(np.std(errors - shape))
        if before >= 1.0 and after > 0.75 * before:
            raise FitError(
                f"the error does not repeat: {before:.1f} degrees became {after:.1f} on samples "
                "not fitted. Check for a loose magnet or lost quadrature counts"
            )
        return after

    # -- the travel --------------------------------------------------------------
    def _travel(self):
        """(low, high): the typical turning point at each end, so one short pass does not count."""
        quad = self._quad
        upper = quad > (quad.min() + quad.max()) / 2.0
        cuts = np.flatnonzero(np.diff(upper)) + 1
        near = 0.15 * np.ptp(quad)
        passes = [
            (p, bool(u)) for p, u in zip(np.split(quad, cuts), upper[[0, *cuts]], strict=True)
        ]
        low = [p.min() for p, up in passes if not up and p.min() < quad.min() + near]
        high = [p.max() for p, up in passes if up and p.max() > quad.max() - near]
        return float(np.median(low)), float(np.median(high))

    def _result(self, points, fit, low, high, held_out):
        centre = (low + high) / 2.0
        offset = centre + fit[0]

        def function(degrees):
            return self._wrapped(degrees - offset - self._basis(degrees) @ fit[1:])

        raw = np.array(list(points), dtype=float)
        left = fit[0] + self._basis(raw) @ fit[1:] - np.array([p[0] for p in points.values()])
        corrected = function(raw)
        actual = corrected + self._wrapped(left)  # the same wrap for both
        grid = np.arange(0.0, 360.0, 0.01)
        middle = float(grid[np.argmin(np.abs(function(grid)))])
        order = np.argsort(actual)
        return HarmonicResult(
            correction=HarmonicCorrection(*(float(v) for v in fit[1:] * DEG)),
            raw=raw[order],
            magnetic=self._wrapped(raw - middle)[order],
            actual=actual[order],
            function=corrected[order],
            samples=np.array([p[1] for p in points.values()])[order],
            travel=(low - centre, high - centre),
            middle=middle,
            rms=float(np.sqrt(np.mean((corrected - actual) ** 2))),
            held_out=held_out,
        )
