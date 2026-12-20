"""Steering solver of the drive stack: a wanted body motion to four wheel angles and speeds.

Ackermann, crab and spot solve each wheel with SwerveInverse. Explicit aims all four wheels
together: the yaw command is a steering rate that is integrated into one shared angle. Angles are
positive to the left and speeds positive forward. Joint signs belong to the adapters. Wheel order
is FL, FR, BL, BR.
"""

import math

from rover_node_kit.values.ramp import Ramp

from rover_drive_kinematics.angles.wrap import Angles
from rover_drive_kinematics.swerve.steer_fold import SteerFold
from rover_drive_kinematics.swerve.swerve_inverse import SwerveInverse
from rover_drive_kinematics.swerve.swerve_limits import MODES, SwerveLimits


class SwerveSolver:
    """Holds the ramped command and where the wheels point, between steps.

    Example:
        solver = SwerveSolver(GeometryLoader.load(GeometryLoader.default_path()))
        angles, speeds = solver.step((0.5, 0.0, 0.0), 0.02)
    """

    def __init__(self, geometry, limits=None, mode="ackermann"):
        self.geometry = geometry
        self.limits = limits or SwerveLimits()
        self._inverse = SwerveInverse(geometry, self.limits)
        self.have = [0.0, 0.0, 0.0]  # ramped vx, vy, omega
        self.wheel_angle = [0.0] * len(geometry.stations)
        self.aim = 0.0  # the shared angle of explicit mode
        self.zeroing = False
        self.mode = "ackermann"
        self.set_mode(mode)

    def set_limits(self, limits):
        """New limits while driving. The ramps go from the motion now to what the new ones allow."""
        self.limits = limits
        self._inverse = SwerveInverse(self.geometry, limits)

    def seed(self, angles):
        """Start from the measured steering angles, so the wheels do not snap at start."""
        limit = self.limits.steer_limit
        self.wheel_angle = [SteerFold.within(float(a), limit) for a in angles]
        self.aim = self.wheel_angle[0]

    def set_mode(self, name):
        """Select one of MODES. ValueError for any other name."""
        name = name.strip().lower()
        if name not in MODES:
            raise ValueError(f"unknown steer mode '{name}', expected one of {MODES}")
        if name != self.mode:
            self.reset_motion()  # the ramp of an axis the old mode ignored must not leak in
        if name == "explicit" and self.mode != "explicit":
            # take over from the front left wheel, then sweep to straight
            self.aim = self.wheel_angle[0]
            self.zeroing = True
        self.mode = name

    def reset_motion(self):
        """Forget the ramped command, used on brake."""
        self.have = [0.0, 0.0, 0.0]

    def step(self, want, dt):
        """Advance by dt toward want = (vx, vy, omega). Returns (angles rad, speeds rad/s)."""
        if not (math.isfinite(dt) and dt > 0.0):
            # no time passed, or a clock that is broken: stand still and move nothing
            return list(self.wheel_angle), [0.0] * len(self.wheel_angle)
        vx, vy, omega = (float(v) for v in want)
        if not all(math.isfinite(v) for v in (vx, vy, omega)):
            vx = vy = omega = 0.0
        self._ramp_line(vx, vy, dt)
        if self.mode == "explicit":
            self.have[2] = 0.0
            return self._aimed(self.have[0], omega, dt)
        lim = self.limits
        yaw_range = lim.max_spin_rate if self.mode == "spot" else lim.max_yaw_rate
        yaw_step = 2.0 * yaw_range / max(0.01, lim.steer_ramp_time) * dt
        self.have[2] = Ramp.toward(self.have[2], SteerFold.within(omega, yaw_range), yaw_step)
        motion = self._inverse.body_motion(self.mode, self.have)
        return self._inverse.step(motion, self.wheel_angle, dt)

    def _ramp_line(self, vx, vy, dt):
        top = self.limits.max_speed
        line_step = top / max(0.01, self.limits.speed_ramp_time) * dt
        if self.mode == "crab":
            self._ramp_crab(vx, vy, top, line_step)
            return
        self.have[0] = Ramp.toward(self.have[0], SteerFold.within(vx, top), line_step)
        self.have[1] = Ramp.toward(self.have[1], SteerFold.within(vy, top), line_step)

    def _ramp_crab(self, vx, vy, top, step):
        """Ramp the crab command so the direction the wheels point does not swing on the way."""
        fast = math.hypot(vx, vy)
        if fast > top:  # clamp the length, so a diagonal keeps its direction
            vx, vy = vx * top / fast, vy * top / fast
        if fast < self.limits.crab_speed_cutoff:
            # a stick resting near centre: its direction is noise, so it asks for no motion
            vx = vy = 0.0
        elif abs(vx) <= self.limits.crab_lateral_snap * abs(vy):
            # a stick is never exactly sideways, and a few percent forward would turn the wheels
            # 180 deg the long way round when the sideways command changes sign
            vx = 0.0
        have_x, have_y = self.have[0], self.have[1]
        if have_x * vx + have_y * vy < 0.0:
            # a reversal: each axis on its own, as the lateral snap above expects
            self.have[0] = Ramp.toward(have_x, vx, step)
            self.have[1] = Ramp.toward(have_y, vy, step)
            return
        # from rest, to a stop, or within the same half: a straight line, so the direction holds
        gap_x, gap_y = vx - have_x, vy - have_y
        gap = math.hypot(gap_x, gap_y)
        if gap <= step:
            self.have[0], self.have[1] = vx, vy
            return
        self.have[0] = have_x + gap_x * step / gap
        self.have[1] = have_y + gap_y * step / gap

    def _aimed(self, speed, rate, dt):
        lim = self.limits
        rate = SteerFold.within(rate, lim.explicit_max_steer_rate)
        if rate != 0.0:
            self.zeroing = False  # steering during the entry sweep takes over
        limit = min(lim.explicit_max_steer_angle, lim.steer_limit)
        if self.zeroing:
            self.aim = Ramp.toward(self.aim, 0.0, lim.explicit_max_steer_rate * dt)
            if abs(self.aim) < 1e-3:
                self.aim, self.zeroing = 0.0, False
        else:
            self.aim = SteerFold.within(self.aim + rate * dt, limit)
        for i, angle in enumerate(self.wheel_angle):
            stepped = Angles.step(angle, self.aim, lim.max_wheel_turn_rate * dt)
            self.wheel_angle[i] = SteerFold.within(stepped, lim.steer_limit)
        wheel_speed = speed / self.geometry.wheel_radius
        return list(self.wheel_angle), [wheel_speed] * len(self.wheel_angle)
