"""What the bench window may send: timed duty runs, and wheel setpoints for the loops. No ROS."""

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class DutyLimits:
    """Caps of a duty run.

    Example:
        DutyLimits(max_duty=0.4)
    """

    max_duty: float = 0.4  # of full duty
    steer_seconds: float = 5.0  # a run that turns the steering; it has only the limit switches
    drive_seconds: float = 600.0  # a drive only run
    zero_frames: int = 25  # zeros sent after a run, then the topic is left alone


@dataclass(frozen=True)
class DutyRun:
    """One wheel's duties until a time."""

    drive: float
    steer: float
    ends_at: float  # s, on the clock given to start


class DutySchedule:
    """The duty runs of the wheels, and the zeros that follow each.

    Example:
        schedule = DutySchedule(DutyLimits())
        schedule.start("br", drive=0.2, steer=0.0, seconds=2.0, now=time.monotonic())
        schedule.tick(time.monotonic())  # {"br": (0.2, 0.0)}
    """

    def __init__(self, limits):
        self.limits = limits
        self._runs = {}
        self._zeros = {}  # wheel: zero frames still to send

    def start(self, wheel, drive, steer, seconds, now):
        """Run one wheel; ValueError with the reason when a value is beyond the limits."""
        self._check(drive, steer, seconds)
        self._zeros.pop(wheel, None)
        self._runs[wheel] = DutyRun(float(drive), float(steer), now + seconds)

    def _check(self, drive, steer, seconds):
        cap = self.limits.max_duty
        if not all(math.isfinite(v) for v in (drive, steer, seconds)):
            raise ValueError("a duty or the time is not a number")
        if abs(drive) > cap or abs(steer) > cap:
            raise ValueError(f"a duty is at most {cap:g} either way")
        if drive == 0.0 and steer == 0.0:
            raise ValueError("both duties are 0: nothing to run")
        if seconds <= 0.0:
            raise ValueError("the time must be above 0 s")
        longest = self.limits.steer_seconds if steer else self.limits.drive_seconds
        if seconds > longest:
            kind = "with steering" if steer else "drive only"
            raise ValueError(f"a run {kind} lasts at most {longest:g} s")

    def stop(self, wheel):
        """End a wheel's run now; zeros follow."""
        if self._runs.pop(wheel, None) is not None or wheel in self._zeros:
            self._zeros[wheel] = self.limits.zero_frames

    def stop_all(self):
        for wheel in list(self._runs):
            self.stop(wheel)

    def running(self, wheel):
        return wheel in self._runs

    def run(self, wheel):
        """The DutyRun of a wheel, or None."""
        return self._runs.get(wheel)

    def tick(self, now):
        """{wheel: (drive, steer)} to send now. A wheel with nothing to send is left out."""
        for wheel, run in list(self._runs.items()):
            if now >= run.ends_at:
                self.stop(wheel)
        out = {wheel: (run.drive, run.steer) for wheel, run in self._runs.items()}
        for wheel in list(self._zeros):
            out[wheel] = (0.0, 0.0)
            self._zeros[wheel] -= 1
            if self._zeros[wheel] <= 0:
                del self._zeros[wheel]
        return out


@dataclass(frozen=True)
class SetpointLimits:
    """Reach of a setpoint: the steering range and the wheel speed of max_speed."""

    steer_limit: float  # rad, configs/mobility/limits.yaml
    max_wheel_speed: float  # rad/s, max_speed over the wheel radius


@dataclass(frozen=True)
class WheelSetpoint:
    """What one wheel's loops are asked for."""

    angle: float  # rad, positive left
    speed: float  # rad/s of the wheel, positive forward


class SetpointBook:
    """The setpoints of the wheels under test, as one mobility/wheel_setpoints message.

    A wheel left out gets no setpoint, and the loops give it no effort.

    Example:
        book = SetpointBook(SetpointLimits(math.radians(90), 4.0))
        book.set("br", angle=0.3, speed=None, measured_angle=0.0)
        names, position, velocity = book.message()
    """

    def __init__(self, limits):
        self.limits = limits
        self._wheels = {}

    def set(self, wheel, angle, speed, measured_angle):
        """Ask a wheel for an angle (rad), a speed (rad/s), or both. A speed alone holds the
        measured angle, an angle alone has speed 0. ValueError with the reason when refused."""
        if angle is None and speed is None:
            raise ValueError("give an angle or a speed")
        if measured_angle is None or not math.isfinite(measured_angle):
            raise ValueError(f"no steering angle from {wheel}: its loops give it no effort")
        target = measured_angle if angle is None else float(angle)
        rate = 0.0 if speed is None else float(speed)
        reach, top = self.limits.steer_limit, self.limits.max_wheel_speed
        if not (math.isfinite(target) and abs(target) <= reach + 1e-9):
            raise ValueError(f"the angle is at most {math.degrees(reach):.0f} deg either way")
        if not (math.isfinite(rate) and abs(rate) <= top + 1e-9):
            raise ValueError(f"the speed is at most {top:.1f} rad/s either way")
        self._wheels[wheel] = WheelSetpoint(target, rate)

    def get(self, wheel):
        """The WheelSetpoint of a wheel, or None."""
        return self._wheels.get(wheel)

    def clear(self, wheel):
        self._wheels.pop(wheel, None)

    def clear_all(self):
        self._wheels.clear()

    def message(self):
        """(names, position, velocity) of a JointState: steering angle and drive speed."""
        names, position, velocity = [], [], []
        for wheel, point in self._wheels.items():
            names += [f"{wheel}_steer", f"{wheel}_drive"]
            position += [point.angle, 0.0]
            velocity += [0.0, point.speed]
        return names, position, velocity
