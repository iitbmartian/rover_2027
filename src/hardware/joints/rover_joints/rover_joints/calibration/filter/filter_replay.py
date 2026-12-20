"""A recording of the steering played through the same SteerFilter as `wheel_joints` runs."""

import math
from dataclasses import dataclass, replace

import numpy as np

from rover_joints.common.board_clock import BoardClock, BoardClockSettings
from rover_joints.common.count_unwrap import CountUnwrap, CountUnwrapSettings
from rover_joints.wheels.steering.steer_filter import SteerFilter

TURN = 2.0 * math.pi
BOARD_RANGE = 64.0  # ms: the board's clock wraps here (Stm32MotorState.board_time_range)
SETTLE = 0.5  # s after the start that the filter needs to find the angle: not scored


def _wrap(angle):
    return (angle + math.pi) % TURN - math.pi


@dataclass(frozen=True)
class ReplayTrace:
    """What one replay gave, in rad and rad/s on one time axis (s from the first sample).

    angle, rate: the filter's; NaN where it had none. magnet, gyro: the calibrated sensors, NaN
    where the sample had none. encoder: the steering encoder, which is taken as true, lined up
    with the magnet once over the whole recording.
    """

    t: np.ndarray
    angle: np.ndarray
    rate: np.ndarray
    magnet: np.ndarray
    encoder: np.ndarray
    gyro: np.ndarray


class FilterReplay:
    """samples: the Samples of the steering motor in time order, settings: the SteerFilterSettings
    of the wheel, calibration: its MotorCalibration. The calls are those of `WheelTrack`: the same
    BoardClock, CountUnwrap, calibration and SteerFilter, so what is tuned here is what runs.
    With `fuse_encoder` False the filter gets no encoder, so the encoder can judge its angle.

    Example:
        replay = FilterReplay(samples, config.track.steer, config.calibration.steer)
        trace = replay.run(SteerFilterNoise(r_magnet=3e-5))
        trace.angle, trace.encoder
    """

    def __init__(self, samples, settings, calibration, fuse_encoder=True):
        self._settings, self._fuse_encoder = settings, fuse_encoder
        clock = BoardClock(BoardClockSettings())
        counts = CountUnwrap(CountUnwrapSettings())
        self._frames, self._encoder, self._magnet, self._gyro = [], [], [], []
        for sample in samples:
            t = self._time(clock, sample)
            encoder = magnet = rate = None
            if math.isfinite(sample.encoder):
                encoder = counts.update(calibration.count(sample.encoder), t)
            if math.isfinite(sample.magnet):
                magnet = calibration.magnet(sample.magnet)
            if math.isfinite(sample.rate):
                rate = calibration.rate(sample.rate)
            self._frames.append((t, magnet, encoder, rate))
            self._encoder.append(math.nan if encoder is None else encoder * TURN / self._counts)
            self._magnet.append(math.nan if magnet is None else self._magnet_angle(magnet))
            self._gyro.append(math.nan if rate is None else rate)
        self._align()

    @property
    def _counts(self):
        return self._settings.encoder_counts_per_rev

    def _magnet_angle(self, counts):
        return _wrap(counts * TURN / self._settings.magnet_counts_per_rev)

    @staticmethod
    def _time(clock, sample):
        if math.isfinite(sample.board_time):
            return clock.sample_time(sample.board_time, BOARD_RANGE, sample.t)
        return sample.t

    def _align(self):
        """Line the encoder up with the magnet: the circular mean of their difference."""
        gaps = [
            m - e
            for m, e in zip(self._magnet, self._encoder, strict=True)
            if math.isfinite(m) and math.isfinite(e)
        ]
        self._offset = (
            math.atan2(sum(map(math.sin, gaps)), sum(map(math.cos, gaps))) if gaps else 0.0
        )

    def __len__(self):
        return len(self._frames)

    def run(self, noise):
        """The ReplayTrace with this SteerFilterNoise."""
        steer = SteerFilter(replace(self._settings, noise=noise))
        angle, rate = [], []
        for t, magnet, encoder, gyro in self._frames:
            encoder = encoder if self._fuse_encoder else None
            estimate = steer.update(t, magnet=magnet, encoder=encoder, rate=gyro)
            angle.append(math.nan if estimate.angle is None else estimate.angle)
            rate.append(math.nan if estimate.rate is None else estimate.rate)
        t = np.array([frame[0] for frame in self._frames])
        return ReplayTrace(
            t=t - t[0] if len(t) else t,
            angle=np.array(angle),
            rate=np.array(rate),
            magnet=np.array(self._magnet),
            encoder=np.array(self._encoder) + self._offset,
            gyro=np.array(self._gyro),
        )
