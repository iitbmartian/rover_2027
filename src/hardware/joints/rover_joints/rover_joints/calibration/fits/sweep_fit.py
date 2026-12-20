"""What the steering sweep gives besides the magnet's error: the gear coupling and the rate
sensor's sign and scale. The steering encoder is taken as true."""

import math

import numpy as np

from rover_joints.calibration.fits.calibration_fit import FitError
from rover_joints.calibration.samples.sample_recorder import COUNT_RANGE

MIN_TURNED = 0.05  # turns of the steering the sweep has to cover
MIN_RATE = 0.05  # rad/s: slower samples say little of the rate sensor's scale
WINDOW = 5  # samples either side over which the encoder's speed is taken


class SweepFit:
    """The samples of the steering motor and of the still drive motor of one sweep, in time order.

    quad_sign: the steering encoder's calibrated sign; counts_per_turn: its counts per turn.

    Example:
        fit = SweepFit(steer_samples, drive_samples, quad_sign=1, counts_per_turn=16128.0)
        fit.coupling(drive_sign=1)      # drive counts per steering turn
        fit.gyro(magnet_sign=1)         # (gyro_sign, gyro_scale)
    """

    def __init__(self, steer, drive, quad_sign, counts_per_turn):
        pairs = [
            (s, d)
            for s, d in zip(steer, drive, strict=False)
            if math.isfinite(s.encoder) and math.isfinite(s.t)
        ]
        if len(pairs) < 2 * WINDOW + 1:
            raise FitError("the sweep has too few samples with a steering count")
        self._steer = [s for s, _ in pairs]
        self._drive = [d for _, d in pairs]
        self._t = np.array([s.t for s in self._steer])
        counts = self._unwrapped(np.array([s.encoder for s in self._steer]))
        self._turns = quad_sign * counts / counts_per_turn  # calibrated direction, turns
        if np.ptp(self._turns) < MIN_TURNED:
            raise FitError(f"the steering moved less than {MIN_TURNED} of a turn in the sweep")

    @staticmethod
    def _unwrapped(values):
        steps = (np.diff(values) + COUNT_RANGE / 2.0) % COUNT_RANGE - COUNT_RANGE / 2.0
        return np.concatenate(([0.0], np.cumsum(steps)))

    def coupling(self, drive_sign):
        """Drive counts, in the drive's calibrated direction, that one steering turn adds.
        FitError when the drive has no count."""
        known = [d.encoder for d in self._drive]
        if not np.all(np.isfinite(known)):
            raise FitError("the drive sent no count during the sweep: check the drive encoder")
        drive = drive_sign * self._unwrapped(np.array(known))
        turns = self._turns - self._turns.mean()
        return float(np.dot(turns, drive - drive.mean()) / np.dot(turns, turns))

    def gyro(self, magnet_sign):
        """(gyro_sign, gyro_scale): the calibrated rate is magnet_sign * gyro_sign * scale * raw.
        FitError when the rate sensor sent nothing or hardly moved against the steering."""
        raw = np.array([s.rate for s in self._steer])
        true = self._rates()
        used = np.isfinite(raw) & (np.abs(true) > MIN_RATE)
        if used.sum() < 20:
            raise FitError("the rate sensor sent too few values while the steering turned")
        gain = float(np.dot(raw[used], true[used]) / np.dot(raw[used], raw[used]))
        if gain == 0.0:
            raise FitError("the rate sensor read nothing while the steering turned")
        return (1 if gain * magnet_sign > 0 else -1), abs(gain)

    def _rates(self):
        """The steering's rate in rad/s from the encoder, over WINDOW samples either side."""
        i = np.arange(len(self._t))
        low, high = np.maximum(i - WINDOW, 0), np.minimum(i + WINDOW, len(i) - 1)
        step = np.maximum(self._t[high] - self._t[low], 1e-6)
        return 2.0 * math.pi * (self._turns[high] - self._turns[low]) / step
