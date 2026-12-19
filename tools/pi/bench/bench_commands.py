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
    """The timed runs of the boards, and the zeros that follow each.

    forms: {board: BoardForm}, with the boxes and limits of each board.

    Example:
        schedule = RunSchedule(forms, zero_frames=25)
        schedule.start("br", {"drive": 0.2}, seconds=2.0, now=time.monotonic())
        schedule.tick(time.monotonic())  # {"br": {"drive": 0.2, "steer": 0.0}}
    """

    def __init__(self, forms, zero_frames=25):
        self.forms, self.zero_frames = forms, zero_frames
        self._runs = {}
        self._zeros = {}  # board: zero frames still to send

    def start(self, board, values, seconds, now):
        """Run one board; a box left out is 0. ValueError with the reason when a value is beyond
        the limits."""
        form = self.forms[board]
        for name, value in values.items():
            form.box(name).check(value)
        self._check_time(form, values, seconds)
        self._zeros.pop(board, None)
        full = {box.name: float(values.get(box.name, 0.0)) for box in form.boxes}
        self._runs[board] = Run(full, now + seconds, seconds)

    @staticmethod
    def _check_time(form, values, seconds):
        if not math.isfinite(seconds):
            raise ValueError("the time is not a number")
        moving = [box for box in form.boxes if values.get(box.name)]
        if not moving:
            raise ValueError("every value is 0: nothing to run")
        if seconds <= 0.0:
            raise ValueError("the time must be above 0 s")
        shortest = min(moving, key=lambda box: box.max_seconds)
        if seconds > shortest.max_seconds:
            raise ValueError(f"a run of {shortest.name} lasts at most {shortest.max_seconds:g} s")

    def hold(self, board, now):
        """Count the seconds of a run from now: the board does not listen yet."""
        run = self._runs[board]
        self._runs[board] = Run(run.values, now + run.seconds, run.seconds)

    def stop(self, board):
        """End a board's run now; zeros follow."""
        if self._runs.pop(board, None) is not None or board in self._zeros:
            self._zeros[board] = self.zero_frames

    def stop_all(self):
        for board in list(self._runs):
            self.stop(board)

    @property
    def boards(self):
        """The boards that run now."""
        return tuple(self._runs)

    def running(self, board):
        return board in self._runs

    def run(self, board):
        """The Run of a board, or None."""
        return self._runs.get(board)

    def words(self, board, now):
        """What runs, for a person."""
        run = self._runs.get(board)
        if run is None:
            return "running   nothing"
        values = "  ".join(f"{name} {value:+.2f}" for name, value in run.values.items())
        return f"running   {values}  {max(0.0, run.ends_at - now):.1f} s left"

    def tick(self, now):
        """{board: {box: value}} to send now. A board with nothing to send is left out."""
        for board, run in list(self._runs.items()):
            if now >= run.ends_at:
                self.stop(board)
        out = {board: run.values for board, run in self._runs.items()}
        for board in list(self._zeros):
            out[board] = {box.name: 0.0 for box in self.forms[board].boxes}
            self._zeros[board] -= 1
            if self._zeros[board] <= 0:
                del self._zeros[board]
        return out


class AxisSpeed:
    """The commands that bring one ODrive axis into closed loop and turn it at a speed.

    The fields of an OdriveAxisCommand as a dict; a field left out is none. While the axis is not
    in closed loop it is asked for it, at zero speed. A zero speed never starts an axis, so a stop
    is only a stop. After a run the axis stays in closed loop at zero speed.

    Example:
        axis = AxisSpeed(odrive_numbers, direction=1.0)
        axis.command(0.2, axis_state=1, now=0.0)["requested_state"]  # 8
    """

    def __init__(self, numbers, direction):
        self._numbers, self._direction = numbers, direction
        self._mode_sent = self._start_sent = -math.inf

    def command(self, speed, axis_state, now):
        """The fields to send now, None for nothing."""
        n = self._numbers
        mode = {"control_mode": n["velocity_mode"], "input_mode": n["passthrough_input"]}
        if axis_state != n["closed_loop_state"]:
            self._mode_sent = -math.inf  # it is told its mode again once it runs
            if speed == 0.0 or now - self._start_sent < n["start_retry_period"]:
                return None
            self._start_sent = now
            return {"requested_state": n["closed_loop_state"], **mode, "input_velocity": 0.0}
        fields = {"input_velocity": self._direction * speed}
        if now - self._mode_sent >= n["mode_resend_period"]:
            self._mode_sent = now
            fields.update(mode)
        return fields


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
