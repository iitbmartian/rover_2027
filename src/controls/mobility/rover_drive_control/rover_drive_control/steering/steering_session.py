"""One drive of the steering: commands in, wheel angles and speeds out. No ROS.

Times are rclpy Time objects passed in by the caller.
"""

from dataclasses import dataclass

from rover_drive_control.steering.command_gate import CommandGate, TimedCommand
from rover_drive_control.steering.explicit_aim import EXPLICIT, ExplicitAim

STILL = (0.0, 0.0, 0.0)


@dataclass(frozen=True)
class SessionSettings:
    """Timing of the session.

    Example:
        SessionSettings(0.5, release_settle=0.2, zero=0.001, dt=0.01)
    """

    command_timeout: float  # s without a command before it counts as zero, 0 is off
    release_settle: float  # s after a brake release in which a zero does not count
    zero: float  # a command this small on every axis asks for no motion
    dt: float  # s between steps


class SteeringSession:
    """Owns the commands, the gate and the solver's progress between steps.

    Example:
        session = SteeringSession(solver, SessionSettings(0.5, 0.2, 0.001, 0.01))
        session.take_velocity((0.5, 0.0, 0.0), now)
        angles, rates, speeds = session.step(now)
    """

    def __init__(self, solver, settings):
        self.solver = solver
        self.settings = settings
        self.velocity = TimedCommand(STILL, settings.command_timeout)
        self.aim = ExplicitAim(settings.command_timeout)
        self.gate = CommandGate(settings.release_settle)
        self._previous = None  # steering angles of the last step

    def retune(self, limits, settings):
        """New solver limits and timing while driving; the commands and the motion stay."""
        self.solver.set_limits(limits)
        self.settings = settings
        self.velocity.timeout = self.aim.rate.timeout = settings.command_timeout
        self.gate.settle = settings.release_settle

    def take_velocity(self, body, now):
        """A body motion command (vx m/s, vy m/s, yaw rate rad/s)."""
        zero = self._zero(*body) and (not self._explicit or self._zero(self.aim.rate.value(now)))
        self.gate.command_arrived(now, zero)
        self.velocity.take(body, now)

    def take_steer_rate(self, rate, now):
        """A steering rate command (rad/s). Only explicit mode uses it."""
        if self._explicit:
            heard = self._velocity_since_release() and self._zero(*self.velocity.latest)
            self.gate.command_arrived(now, heard and self._zero(rate))
        self.aim.rate.take(rate, now)

    def set_brake(self, engaged, now):
        """Follow the brake. True when this released a stop."""
        if engaged:
            self.gate.engage()
            self.solver.reset_motion()
            return False
        return self.gate.release(now)

    def sender_lost(self, now):
        """True when cmd_vel went silent while its sender still asked for motion.

        A zero before the silence is a deliberate stop."""
        if not self.velocity.timed_out(now):
            return False
        rate = (self.aim.rate.latest,) if self._explicit else ()
        return not self._zero(*self.velocity.latest, *rate)

    def seed(self, angles):
        """Start from the measured steering angles."""
        self.solver.seed(angles)
        self._previous = list(self.solver.wheel_angle)  # so the first rate is not a spike

    def step(self, now):
        """Advance one period. Returns (angles rad, angle rates rad/s, wheel speeds rad/s)."""
        want = STILL
        if self.gate.open:
            body = self.velocity.value(now)
            want = self.aim.solver_input(self.solver.mode, body, now)
        angles, speeds = self.solver.step(want, self.settings.dt)
        previous = self._previous or angles
        rates = [(a - p) / self.settings.dt for a, p in zip(angles, previous, strict=True)]
        self._previous = list(angles)
        return list(angles), rates, list(speeds)

    @property
    def _explicit(self):
        return self.solver.mode == EXPLICIT

    def _velocity_since_release(self):
        """True without a velocity sender, or when it was heard after the release. One that was
        blocked on its way during a stop may still hold its stick."""
        released = self.gate.released
        return self.velocity.time is None or released is None or self.velocity.time > released

    def _zero(self, *values):
        return all(abs(v) <= self.settings.zero for v in values)
