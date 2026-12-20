"""What is known of one wheel from its board's raw frames: the drive's position and speed, the
steering angle and rate, the limit switches and the currents."""

import math
from dataclasses import dataclass, field, replace

from rover_joints.calibration.wheel_calibration import WheelCalibration
from rover_joints.common.board_clock import BoardClock, BoardClockSettings
from rover_joints.common.count_unwrap import CountUnwrap, CountUnwrapSettings
from rover_joints.wheels.drive.drive_counter import DriveCounter, DriveCounterSettings
from rover_joints.wheels.steering.agreement_check import AgreementCheck, AgreementSettings
from rover_joints.wheels.steering.continuous_angle import ContinuousAngle
from rover_joints.wheels.steering.steer_filter import SteerFilter, SteerFilterSettings


@dataclass(frozen=True)
class WheelTrackSettings:
    """The settings of the estimators of one wheel.

    Example:
        WheelTrackSettings(drive=DriveCounterSettings(ticks_per_rev=10562.0))
    """

    drive: DriveCounterSettings = field(default_factory=DriveCounterSettings)
    steer: SteerFilterSettings = field(default_factory=SteerFilterSettings)
    clock: BoardClockSettings = field(default_factory=BoardClockSettings)
    max_gap: float = 3.0  # s between two frames over which a count step could alias
    calibration: WheelCalibration = field(default_factory=WheelCalibration)
    agreement: AgreementSettings = field(default_factory=AgreementSettings)
    filter_verified: bool = False  # a person checked the noise of the steering filter


def _known(value):
    return value is not None and math.isfinite(value)


def _seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class WheelTrack:
    """Keeps one wheel's newest values from the frames of its two motors.

    The drive's quadrature count becomes a wheel position and speed (DriveCounter), the steering's
    magnet angle, quadrature count and rate sensor become an angle and rate (SteerFilter). The
    angle is continuous: past 180 deg it reads 190 deg, not -170 deg (ContinuousAngle). Both run on
    the board's own sample times (BoardClock), so a late frame moves nothing. After a lost board or
    a lost magnet the angle goes on at the turn it had, so a short dropout at 190 deg does not come
    back as -170 deg. When magnet and encoder disagree, the old angle is held for a few samples
    and then goes on from the magnet. A state that repeats the sample of the last one (a
    frame of the other motor) updates the limits and currents only. The steering also turns the
    drive's encoder through the bevel gears: the drive's `coupling` counts per steering turn are
    taken out of its count, so a steering move is not read as driving.

    Example:
        track = WheelTrack(WheelTrackSettings())
        track.take(t, steer, drive, ready)   # steer, drive: the Stm32MotorState of each motor
        track.position, track.speed, track.angle, track.angle_rate
    """

    def __init__(self, settings):
        self._settings = settings
        self.position = 0.0  # rad of the wheel, accumulated
        self.speed = None  # rad/s of the wheel, None while unknown
        self.angle = None  # rad of the steering, None while unknown
        self.angle_rate = 0.0
        self.drive_current = math.nan
        self.steer_current = math.nan
        self.limit1 = False  # steering end stop of direction 0 pressed
        self.limit2 = False
        self.switches = (
            -1,
            -1,
        )  # limit1 and limit2 as the board sent them: 1, 0 or -1 not reported
        self.magnet_ok = False  # the steering filter has a magnet angle
        self.magnet_seen = False  # the newest steering frame carried a magnet angle
        self.rate_ok = False  # the newest steering frame carried a rate
        self.disagrees = False  # magnet and quadrature moved differently: the old angle is held
        self.disagreements = 0  # times that happened since the start
        self._agreement = self._new_agreement()
        self._drive_clock = BoardClock(settings.clock)
        self._steer_clock = BoardClock(settings.clock)
        self._drive = DriveCounter(settings.drive)
        self._steer = SteerFilter(settings.steer)
        self._continuous = ContinuousAngle()
        self._steer_counts = self._new_counts()
        self._steer_travel = self._new_counts()  # kept through a dropout: the coupling needs it
        self._steer_travel_counts = 0.0  # counts of the steering since the start, calibrated
        self._drive_angle = 0.0
        self._sample = None  # of the newest state with new values
        self._stamps = {}  # motor -> the stamp of its newest frame taken

    def _new_counts(self):
        return CountUnwrap(CountUnwrapSettings(max_gap=self._settings.max_gap))

    def _new_agreement(self):
        counts = self._settings.steer.encoder_counts_per_rev
        return AgreementCheck(replace(self._settings.agreement, quad_counts_per_turn=counts))

    def configure(self, settings):
        """New settings while the track runs; samples, filter state and position stay. A new
        steering calibration starts the steering again, with its agreement check, and any new
        calibration starts the drive's count again, as the counts before no longer fit."""
        changed = settings.calibration != self._settings.calibration
        recalibrated = settings.calibration.steer != self._settings.calibration.steer
        # the same counts are another angle with other counts per turn
        self._drive_angle *= self._settings.drive.ticks_per_rev / settings.drive.ticks_per_rev
        self._settings = settings
        self._drive_clock.configure(settings.clock)
        self._steer_clock.configure(settings.clock)
        self._drive.configure(settings.drive)
        self._steer.configure(settings.steer)
        if changed:
            self._drive, self._drive_angle = DriveCounter(settings.drive), 0.0
            self._steer_travel, self._steer_travel_counts = self._new_counts(), 0.0
            self.speed = None
        if recalibrated:
            self._steer = SteerFilter(settings.steer)
            self._steer_counts = self._new_counts()
            self._agreement = self._new_agreement()
            self._continuous.restart()
            self.angle, self.angle_rate = None, 0.0
            self.magnet_ok = self.disagrees = False

    @property
    def steer_counts_per_turn(self):
        """Quadrature counts of one steering turn: the calibrated value or the motor's."""
        return self._settings.steer.encoder_counts_per_rev

    @property
    def calibration(self):
        return self._settings.calibration

    @property
    def steer_calibrated(self):
        """A person checked the steering's sensors and its filter."""
        return self._settings.calibration.steer.verified and self._settings.filter_verified

    @property
    def drive_calibrated(self):
        """A person checked the drive's sensor."""
        return self._settings.calibration.drive.verified

    @property
    def sample_time(self):
        """Seconds of the newest sample taken, None before any."""
        return self._sample

    def take(self, t, steer, drive, ready):
        """A state of this wheel's board. t: seconds of its newest sample, None: it has none.

        Returns True when the state carried a sample newer than the one before.
        """
        self.limit1, self.limit2 = steer.limit1 == 1, steer.limit2 == 1
        self.switches = (int(steer.limit1), int(steer.limit2))
        self.drive_current, self.steer_current = drive.current, steer.current
        if t is None or t == self._sample:
            return False
        self._sample = t
        if self._is_new("steer", steer):  # first: the drive takes the steering's turns out
            self._take_steer(steer, ready)
        if self._is_new("drive", drive):
            self._take_drive(drive, ready)
        if not ready:
            self._lose_drive()
            self._lose_steer()
        return True

    def board_restarted(self):
        """The board says it restarted: its counters start again, the position and the turn stay."""
        self._drive.counter_restarted()
        self._steer_counts.counter_restarted()
        self._steer_travel.counter_restarted()
        self._agreement = self._new_agreement()  # it may have compared with the new counter

    def _is_new(self, name, motor):
        stamp = (motor.stamp.sec, motor.stamp.nanosec)
        if self._stamps.get(name) == stamp:
            return False
        self._stamps[name] = stamp
        return True

    def _sample_time(self, clock, motor):
        if not (_known(motor.board_time) and _known(motor.board_time_range)):
            return None
        return clock.sample_time(motor.board_time, motor.board_time_range, _seconds(motor.stamp))

    def _lose_drive(self):
        self.speed = None

    def _lose_steer(self):
        if self.angle is not None or self.magnet_ok:
            self._steer = SteerFilter(self._settings.steer)
            self._steer_counts = self._new_counts()
            self._agreement.rebase()
        self.angle, self.angle_rate = None, 0.0
        self.magnet_ok = self.rate_ok = self.magnet_seen = False

    def _take_drive(self, drive, ready):
        t = self._sample_time(self._drive_clock, drive) if ready else None
        if t is None or not _known(drive.encoder.count):
            self._lose_drive()
            return
        calibration = self._settings.calibration.drive
        turns = self._steer_travel_counts / self._settings.steer.encoder_counts_per_rev
        coupled = calibration.coupling * turns  # the drive counts the steering put on it
        estimate = self._drive.update(calibration.count(drive.encoder.count), t, coupled)
        self.position += estimate.angle - self._drive_angle
        self._drive_angle = estimate.angle
        self.speed = estimate.speed

    def _take_steer(self, steer, ready):
        t = self._sample_time(self._steer_clock, steer) if ready else None
        if t is None:
            self._lose_steer()
            return
        calibration = self._settings.calibration.steer
        encoder = magnet = rate = None
        if _known(steer.encoder.count):
            count = calibration.count(steer.encoder.count)
            encoder = self._steer_counts.update(count, t)
            if self._steer_counts.restarted:  # a long gap: the turn in it was not counted
                self._agreement.rebase()
            self._steer_travel_counts = self._steer_travel.update(count, t)
        if _known(steer.magnetic_encoder.count):
            magnet = calibration.magnet(steer.magnetic_encoder.count)
        if _known(steer.imu.gyro_rate):
            rate = calibration.rate(steer.imu.gyro_rate)
        if encoder is not None and magnet is not None:
            self._agreement.take(magnet, encoder)
        self.disagreements += self._agreement.disagrees and not self.disagrees
        self.disagrees = self._agreement.disagrees
        estimate = self._steer.update(t, magnet=magnet, encoder=encoder, rate=rate)
        valid = estimate.valid
        if not (valid and self.disagrees and self.angle is not None):  # else the old angle holds
            self.angle = self._continuous.update(estimate.angle) if valid else None
        self.angle_rate = estimate.rate if valid and estimate.rate is not None else 0.0
        self.magnet_ok = valid
        self.magnet_seen = magnet is not None
        self.rate_ok = rate is not None
