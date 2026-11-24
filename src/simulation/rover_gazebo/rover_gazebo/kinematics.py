"""Four-wheel-steer kinematics: a body command in, steering angles and wheel speeds out.

Three of the four driving modes ask for a body motion and solve for the wheels. All three reduce to
the same two lines: give every wheel the ground velocity its station would have under the commanded
body motion, then point the wheel along it and roll it at that speed.

    v_wheel = v_body + omega x r

  ackermann  the body moves forward and yaws, so the rover follows an arc. Front and rear wheels
             counter-steer, which roughly halves the turning circle.
  crab       the body translates without yawing, linear y is the sideways part.
  spot       the body yaws with no translation, the rover spins in place.
  explicit   not a body motion. angular z is a steering rate, integrated into one angle shared by
             all four wheels, and linear x is handed to every wheel as its own speed.
  explicit_pid  the same movement, but the result is a target for a per-joint controller to track
             and not a command for the ideal controllers.

Writing it as one velocity field means there is no singularity at zero speed, and spot mode is just
the case where linear x is zero. Only the speed is ramped, the wheel angle is rate limited too, so a
command that flips direction sweeps the wheels instead of snapping them.

No ROS import, the node is a thin wrapper around this class.
"""

import math
from dataclasses import dataclass, field

from rover_gazebo.limits import angle_ramp, clamp, ramp

MODES = ("ackermann", "crab", "spot", "explicit", "explicit_pid")
EXPLICIT_MODES = ("explicit", "explicit_pid")


@dataclass(frozen=True)
class Station:
    """One wheel position in base_link axes (x forward, y left) and its joint sign conventions."""

    x: float
    y: float
    steer_sign: float  # +1 when a positive joint angle points the wheel left
    drive_sign: float  # +1 when a positive joint speed rolls the rover forward


@dataclass
class DriveLimits:
    max_speed: float = 1.0  # m/s
    min_turn_radius: float = 0.8  # m, tightest arc
    max_steer_angle: float = 1.5708  # rad
    max_yaw_rate: float = 1.0  # rad/s, ackermann yaw rate range, calibrates steer_ramp_time
    max_spin_rate: float = 0.7854  # rad/s, spot mode
    max_wheel_turn_rate: float = 2.0  # rad/s, limit on how fast a solved wheel angle may change
    explicit_max_steer_angle: float = 1.5708  # rad, explicit mode's own clamp on the aim
    explicit_max_steer_rate: float = 1.0  # rad/s, ceiling on an incoming sweep rate
    speed_ramp_time: float = 1.2  # s, standstill to full speed
    steer_ramp_time: float = 0.8  # s, lock to lock


@dataclass
class Command:
    steer: list  # four steering angles in joint convention, rad
    wheel: list  # four wheel speeds in joint convention, rad/s
    kind: str  # "ideal" for the group controllers, "pid_target" for the per-joint controller
    aim: float = None  # explicit modes: the shared steering angle, rad


@dataclass
class FourWheelSteer:
    stations: list
    wheel_radius: float
    limits: DriveLimits
    dt: float
    mode: str = "ackermann"
    have: list = field(default_factory=lambda: [0.0, 0.0, 0.0])  # ramped vx, vy, omega
    wheel_angle: list = field(default_factory=lambda: [0.0] * 4)  # continuous per-wheel heading
    steer_aim: float = 0.0
    zeroing: bool = False
    last_fl_angle: float = 0.0

    def set_mode(self, name):
        """Switch mode. Returns True when the controller pair must be handed over.

        Entering explicit from another mode takes over from wherever the front-left wheel is, then
        sweeps to straight ahead, so the wheels never snap.
        """
        if name not in MODES:
            raise ValueError(f"unknown steer mode {name!r}")
        was_pid, now_pid = self.mode == "explicit_pid", name == "explicit_pid"
        if name != self.mode:
            if name in EXPLICIT_MODES and self.mode not in EXPLICIT_MODES:
                self.steer_aim = self.last_fl_angle
                self.zeroing = True
        self.mode = name
        return was_pid != now_pid

    def step(self, want):
        """One tick. want is (linear x, linear y, angular z). A non-finite component means stop."""
        want = list(want)
        if not all(math.isfinite(v) for v in want):
            want = [0.0, 0.0, 0.0]
        lim = self.limits
        top = lim.max_speed

        lin_step = top / max(0.01, lim.speed_ramp_time) * self.dt
        ang_range = lim.max_spin_rate if self.mode == "spot" else lim.max_yaw_rate
        ang_step = 2.0 * ang_range / max(0.01, lim.steer_ramp_time) * self.dt
        self.have[0] = ramp(self.have[0], clamp(want[0], top), lin_step)
        self.have[1] = ramp(self.have[1], clamp(want[1], top), lin_step)

        if self.mode in EXPLICIT_MODES:
            # angular z is a steering rate here, so it is integrated and not ramped
            self.have[2] = 0.0
            return self._explicit(self.have[0], want[2])

        self.have[2] = ramp(self.have[2], want[2], ang_step)
        vx, vy, omega = self.have
        angles, speeds = [], []
        for i, st in enumerate(self.stations):
            wx, wy = self._ground_velocity(st, vx, vy, omega)
            angle = self._wheel_angle(i, math.atan2(wy, wx))
            # Drive at the part of the desired ground velocity that lies along the wheel as it
            # points now, so a wheel still turning eases off and does not scrub sideways. The sign
            # comes out by itself: a folded, reversed target gives a negative projection.
            speed = wx * math.cos(angle) + wy * math.sin(angle)
            if i == 0:
                self.last_fl_angle = angle
            angles.append(st.steer_sign * angle)
            speeds.append(st.drive_sign * speed / self.wheel_radius)
        return Command(angles, speeds, "ideal")

    def _ground_velocity(self, st, vx, vy, omega):
        if self.mode == "crab":
            return vx, vy  # every wheel parallel, the body translates and never yaws
        if self.mode == "spot":
            spin = clamp(omega, self.limits.max_spin_rate)
            return -spin * st.y, spin * st.x
        # Ackermann: curvature is capped, not yaw rate, so the turn stays inside the tightest arc
        # the steering can reach at any speed.
        cap = abs(vx) / max(1e-6, self.limits.min_turn_radius)
        w = clamp(omega, cap)
        return vx - w * st.y, w * st.x

    def _wheel_angle(self, i, raw_target):
        """Next angle of wheel i toward raw_target, folded to the nearer of target and reverse.

        The fold is decided from where the wheel is now, before the rate limit. Folding after the
        ramp let the internal angle overshoot toward its raw target and jump about 180 degrees in
        one tick when it crossed 90 degrees.
        """
        current = self.wheel_angle[i]
        diff = (raw_target - current + math.pi) % (2 * math.pi) - math.pi
        if diff > math.pi / 2:
            target = raw_target - math.pi
        elif diff < -math.pi / 2:
            target = raw_target + math.pi
        else:
            target = raw_target
        max_delta = self.limits.max_wheel_turn_rate * self.dt
        angle = clamp(angle_ramp(current, target, max_delta), self.limits.max_steer_angle)
        self.wheel_angle[i] = angle
        return angle

    def _explicit(self, speed, rate):
        """Aim the wheels, then roll them. The aim only moves while a rate arrives."""
        lim = self.limits
        top_rate = lim.explicit_max_steer_rate
        rate = clamp(rate, top_rate)
        if rate != 0.0:
            self.zeroing = False  # a steering key during the entry sweep takes over
        if self.zeroing:
            self.steer_aim = ramp(self.steer_aim, 0.0, top_rate * self.dt)
            if abs(self.steer_aim) < 1e-3:
                self.steer_aim = 0.0
                self.zeroing = False
        else:
            self.steer_aim = clamp(self.steer_aim + rate * self.dt, lim.explicit_max_steer_angle)
        self.last_fl_angle = self.steer_aim
        self.wheel_angle = [self.steer_aim] * 4  # so a later mode sweeps from where this left it
        angles = [st.steer_sign * self.steer_aim for st in self.stations]
        speeds = [st.drive_sign * speed / self.wheel_radius for st in self.stations]
        kind = "pid_target" if self.mode == "explicit_pid" else "ideal"
        return Command(angles, speeds, kind, aim=self.steer_aim)
