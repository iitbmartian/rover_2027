"""The wheel bench behind the dashboard's Bench screen: bench_gui.py without its window. No ROS.

The page polls; when the polls stop, every motor stops (page closed, browser hung, laptop asleep).
"""

import math
import threading
from dataclasses import dataclass

DUTY, LOOPS = "duty", "loops"


@dataclass(frozen=True)
class BenchTimes:
    """Seconds.

    Example:
        BenchTimes(deadman=1.0)
    """

    deadman: float = 1.0  # without a poll before every motor stops
    settle: float = 2.0  # after the node starts, until it knows who else sends commands
    forget: float = (
        10.0  # without a poll before the node goes: it hears about 800 messages a second
    )
    send_period: float = 0.02  # duties and setpoints at 50 Hz


class BenchSession:
    """Duty runs and setpoints of four wheels, for one page at a time.

    make_node(): a BenchNode; drop_node(node) ends it; describe(view): the lines of a WheelView.
    tick(now) runs often from the ROS thread, everything else from the server's threads.
    """

    def __init__(self, wheels, duty, setpoints, make_node, drop_node, describe, times, clock):
        self.wheels = tuple(wheels)
        self._duty, self._setpoints = duty, setpoints
        self._make_node, self._drop_node, self._describe = make_node, drop_node, describe
        self._times, self._clock = times, clock
        self._lock = threading.RLock()
        self._node = None
        self._mode = DUTY
        self._made = self._polled = self._next_send = 0.0

    # -- the page ------------------------------------------------------------------------------
    def poll(self, mode):
        """Everything the page shows, and the sign that it is still there."""
        if mode not in (DUTY, LOOPS):
            raise ValueError(f"mode is {DUTY} or {LOOPS}")
        with self._lock:
            now = self._clock()
            if mode != self._mode:
                self._halt()
                self._mode = mode
            if self._node is None:
                self._node, self._made = self._make_node(), now
            self._polled = now
            node = self._node
            limits = self._setpoints.limits
            return {
                "blocker": self._blocker(now),
                "brake": node.brake,
                "brake_answer": node.brake_answer,
                "max_duty": self._duty.limits.max_duty,
                "steer_limit_deg": math.degrees(limits.steer_limit),
                "max_wheel_speed": limits.max_wheel_speed,
                "wheels": {w: self._wheel(w, now) for w in self.wheels},
            }

    def _wheel(self, wheel, now):
        lines = [*self._describe(self._node.book.view(wheel, now)), self._command_line(wheel, now)]
        if self._mode == DUTY:
            return {"lines": lines, "active": self._duty.running(wheel)}
        return {"lines": lines, "active": self._setpoints.get(wheel) is not None}

    def _command_line(self, wheel, now):
        if self._mode == DUTY:
            run = self._duty.run(wheel)
            if run is None:
                return "running   nothing"
            left = max(0.0, run.ends_at - now)
            return f"running   drive {run.drive:+.2f}  steer {run.steer:+.2f}  {left:.1f} s left"
        point = self._setpoints.get(wheel)
        if point is None:
            return "setpoint  none (no effort)"
        return (
            f"setpoint  theta {math.degrees(point.angle):+.1f} deg  omega {point.speed:+.2f} rad/s"
        )

    def _blocker(self, now):
        if now - self._made < self._times.settle:
            return "looking for the rover's nodes..."
        return self._node.duty_blocker() if self._mode == DUTY else self._node.setpoint_blocker()

    # -- commands: ValueError with the reason when refused ---------------------------------------
    def _ready(self, wheel, mode):
        now = self._clock()
        if wheel not in self.wheels:
            raise ValueError(f"no wheel {wheel}")
        if self._node is None or now - self._polled > self._times.deadman:
            raise ValueError("the Bench screen is not open")
        if mode != self._mode:
            raise ValueError("the Bench screen is in the other mode")
        blocker = self._blocker(now)
        if blocker:
            raise ValueError(blocker)
        return now

    def start_duty(self, wheel, drive, steer, seconds):
        with self._lock:
            now = self._ready(wheel, DUTY)
            if self._node.brake:
                raise ValueError("the brake is engaged")
            self._duty.start(wheel, drive, steer, seconds, now)

    def set_point(self, wheel, theta_deg, omega):
        with self._lock:
            now = self._ready(wheel, LOOPS)
            angle = None if theta_deg is None else math.radians(theta_deg)
            self._setpoints.set(wheel, angle, omega, self._node.book.angle(wheel, now))

    def stop(self, wheel):
        with self._lock:
            self._duty.stop(wheel)
            self._setpoints.clear(wheel)

    def stop_all(self):
        """Every wheel stops. With setpoints the brake is engaged too: without them the loops hold
        the wheels still, and only the brake cuts their effort."""
        with self._lock:
            had_setpoints = bool(self._setpoints.message()[0])
            self._halt()
            if had_setpoints and self._node and self._node.brake is False:
                self._node.request_brake(True)

    def _halt(self):
        self._duty.stop_all()
        self._setpoints.clear_all()

    def check(self, wheel, ask):
        """ask(frames, answer) asks the board; answer(check, problem) may come from any thread."""
        with self._lock:
            if wheel not in self.wheels or self._node is None:
                raise ValueError("the Bench screen is not open")
            node = self._node

        def answer(found, problem):
            with self._lock:
                node.book.take_check(wheel, found, self._clock(), problem)

        ask(node.frames[wheel], answer)

    # -- the ROS thread --------------------------------------------------------------------------
    @property
    def lock(self):
        """Held while the node's callbacks run."""
        return self._lock

    @property
    def open(self):
        return self._node is not None

    def forget_brake(self):
        """The brake node is gone, so what it said last no longer holds."""
        with self._lock:
            if self._node is not None:
                self._node.brake = None

    def tick(self, now):
        """Send what is due, and stop everything when the page has gone."""
        with self._lock:
            if self._node is None:
                return
            silent = now - self._polled
            if silent > self._times.deadman:
                self._halt()
            if now >= self._next_send:
                self._next_send = now + self._times.send_period
                self._send(now)
            if silent > self._times.forget:
                self._close()

    def _send(self, now):
        if self._mode == DUTY and (self._node.brake or self._blocker(now)):
            self._duty.stop_all()
        duties = self._duty.tick(now)  # in either mode: the zeros after a run go out
        if duties:
            self._node.send_duties(duties)
        names, position, velocity = self._setpoints.message()
        if names and self._blocker(now):
            self._setpoints.clear_all()
        elif names:
            self._node.send_setpoints(names, position, velocity)

    def _close(self):
        node, self._node = self._node, None
        self._drop_node(node)

    def shut(self):
        """Stop every wheel, send the zeros of the runs that were going, and drop the node."""
        with self._lock:
            if self._node is None:
                return
            self._halt()
            for _ in range(self._duty.limits.zero_frames):
                duties = self._duty.tick(self._clock())
                if duties:
                    self._node.send_duties(duties)
            self._close()
