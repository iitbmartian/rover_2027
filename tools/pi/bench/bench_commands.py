"""What the Bench may send: timed runs of any board, and wheel setpoints for the loops. No ROS."""

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class Run:
    """One board's values until a time."""

    values: dict  # {box name: value}
    ends_at: float  # s, on the clock given to start
    seconds: float


class RunSchedule:
    """The timed runs of the boards.

    forms: {board: BoardForm}, with the boxes and limits of each board.

    Example:
        schedule = RunSchedule(forms)
        schedule.start("br", {"M2": 0.2}, seconds=2.0, now=time.monotonic())
        schedule.tick(time.monotonic())  # {"br": Run({"M1": 0.0, "M2": 0.2}, ...)}
    """

    def __init__(self, forms):
        self.forms = forms
        self._runs = {}

    def start(self, board, values, seconds, now):
        """Run one board; a box left out is 0. ValueError with the reason when a value is beyond
        the limits."""
        form = self.forms[board]
        for name, value in values.items():
            form.box(name).check(value)
        if form.together and len(values) < len(form.boxes):
            raise ValueError("give every value: the servo moves with each run")
        self._check_time(form, values, seconds)
        full = {box.name: float(values.get(box.name, 0.0)) for box in form.boxes}
        self._runs[board] = Run(full, now + seconds, seconds)

    @staticmethod
    def _check_time(form, values, seconds):
        if not math.isfinite(seconds):
            raise ValueError("the time is not a number")
        moving = form.boxes if form.together else [b for b in form.boxes if values.get(b.name)]
        if not moving:
            raise ValueError("every value is 0: nothing to run")
        if seconds <= 0.0:
            raise ValueError("the time must be above 0 s")
        shortest = min(moving, key=lambda box: box.max_seconds)
        if seconds > shortest.max_seconds:
            raise ValueError(f"a run of {shortest.name} lasts at most {shortest.max_seconds:g} s")

    def stop(self, board):
        """End a board's run now."""
        self._runs.pop(board, None)

    def running(self, board):
        return board in self._runs

    def words(self, board, now):
        """What runs, for a person."""
        run = self._runs.get(board)
        if run is None:
            return "running   nothing"
        values = "  ".join(f"{name} {value:+.2f}" for name, value in run.values.items())
        return f"running   {values}  {max(0.0, run.ends_at - now):.1f} s left"

    def tick(self, now):
        """{board: Run} of the boards that run now; a run whose time is up ends."""
        self._runs = {board: run for board, run in self._runs.items() if now < run.ends_at}
        return dict(self._runs)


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
