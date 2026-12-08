"""Steering solver of the drive stack: a wanted body motion to four wheel angles and speeds.

Ackermann, crab and spot solve each wheel from one velocity field, v_wheel = v_body + omega x r.
Explicit aims all four wheels together: the yaw command is a steering rate that is integrated into
one shared angle. Angles are positive to the left and speeds positive forward. Joint signs belong
to the adapters. Wheel order is FL, FR, BL, BR.
"""

import math
from dataclasses import dataclass

import numpy as np
from rover_node_kit.rover_config import rover_limits

from rover_drive_kinematics.ramps import angle_step, ramp, wrap

LIMITS = rover_limits()  # rover_description/config/rover_limits.yaml, the one home
MODES = ("ackermann", "crab", "spot", "explicit")


@dataclass
class SwerveLimits:
    max_speed: float = LIMITS["max_speed"]  # m/s
    max_yaw_rate: float = LIMITS["max_yaw_rate"]  # rad/s, ackermann and crab, sets the steer ramp
    max_spin_rate: float = LIMITS["max_spin_rate"]  # rad/s, spot
    min_turn_radius: float = LIMITS["min_turn_radius"]  # m, tightest arc
    max_wheel_turn_rate: float = 2.0  # rad/s, how fast a solved wheel angle may change
    speed_ramp_time: float = 1.2  # s, standstill to full speed
    steer_ramp_time: float = 0.8  # s, lock to lock
    explicit_max_steer_angle: float = LIMITS["steer_limit"]  # rad, clamp on the shared aim
    explicit_max_steer_rate: float = 1.0  # rad/s, ceiling on the sweep
    hold_epsilon: float = 1e-3  # m/s, below this a wheel holds its angle
    steer_limit: float = LIMITS["steer_limit"]  # rad, how far the steering joints may turn


def _clamp(value, limit):
    return max(-limit, min(limit, value))


class SwerveSolver:
    """Holds the ramped command and where the wheels point, between steps."""

    def __init__(self, geometry, limits=None, mode="ackermann"):
        self.geometry = geometry
        self.limits = limits or SwerveLimits()
        self.have = [0.0, 0.0, 0.0]  # ramped vx, vy, omega
        self.wheel_angle = [0.0] * len(geometry.stations)
        self.aim = 0.0  # the shared angle of explicit mode
        self.zeroing = False
        self.mode = "ackermann"
        self.set_mode(mode)

    def seed(self, angles):
        """Start from the measured steering angles, so the wheels do not snap at start."""
        self.wheel_angle = [_clamp(float(a), self.limits.steer_limit) for a in angles]
        self.aim = self.wheel_angle[0]

    def set_mode(self, name):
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
        """Forget the ramped command, used on e-stop."""
        self.have = [0.0, 0.0, 0.0]

    def step(self, want, dt):
        """Advance by dt toward want = (vx, vy, omega). Returns (angles rad, speeds rad/s)."""
        if not (math.isfinite(dt) and dt > 0.0):
            # no time passed, or a clock that is broken: stand still and move nothing
            return list(self.wheel_angle), [0.0] * len(self.wheel_angle)
        vx, vy, omega = (float(v) for v in want)
        if not all(math.isfinite(v) for v in (vx, vy, omega)):
            vx = vy = omega = 0.0
        lim = self.limits
        top = lim.max_speed
        line_step = top / max(0.01, lim.speed_ramp_time) * dt
        if self.mode == "crab":
            fast = math.hypot(vx, vy)
            if fast > top:  # clamp the length, so a diagonal keeps its direction
                vx, vy = vx * top / fast, vy * top / fast
        self.have[0] = ramp(self.have[0], _clamp(vx, top), line_step)
        self.have[1] = ramp(self.have[1], _clamp(vy, top), line_step)
        if self.mode == "explicit":
            self.have[2] = 0.0
            return self._aimed(self.have[0], omega, dt)
        yaw_range = lim.max_spin_rate if self.mode == "spot" else lim.max_yaw_rate
        yaw_step = 2.0 * yaw_range / max(0.01, lim.steer_ramp_time) * dt
        self.have[2] = ramp(self.have[2], _clamp(omega, yaw_range), yaw_step)
        return self._solved(dt)

    def _body_motion(self):
        vx, vy, omega = self.have
        if self.mode == "crab":
            return vx, vy, 0.0
        if self.mode == "spot":
            return 0.0, 0.0, omega
        # ackermann caps curvature, so the arc is reachable at any speed
        cap = abs(vx) / max(1e-6, self.limits.min_turn_radius)
        return vx, 0.0, _clamp(omega, cap)

    def _solved(self, dt):
        vx, vy, omega = self._body_motion()
        lim = self.limits
        angles, speeds = [], []
        for i, station in enumerate(self.geometry.stations):
            wx, wy = vx - omega * station.y, vy + omega * station.x
            current = self.wheel_angle[i]
            if math.hypot(wx, wy) < lim.hold_epsilon:
                target = current  # nothing asked of this wheel: hold, do not snap
            else:
                target = self._fold(math.atan2(wy, wx), current)
            angle = angle_step(current, target, lim.max_wheel_turn_rate * dt)
            angle = _clamp(angle, lim.steer_limit)
            self.wheel_angle[i] = angle
            # the part of the wanted velocity along where the wheel points now
            speed = wx * math.cos(angle) + wy * math.sin(angle)
            angles.append(angle)
            speeds.append(speed / self.geometry.wheel_radius)
        return angles, speeds

    def _fold(self, raw, current):
        """raw or its reverse: reachable within the steer limit and closest to current."""
        limit = self.limits.steer_limit
        best, best_cost = None, None
        for candidate in (raw, raw + math.pi, raw - math.pi):
            near = current + wrap(candidate - current)
            for angle in (near, near + 2 * math.pi, near - 2 * math.pi):
                cost = abs(angle - current)
                if abs(angle) > limit + 1e-9:
                    cost += 10.0  # out of reach, only if nothing else is
                if best_cost is None or cost < best_cost:
                    best, best_cost = angle, cost
        return _clamp(best, limit)

    def _aimed(self, speed, rate, dt):
        lim = self.limits
        rate = _clamp(rate, lim.explicit_max_steer_rate)
        if rate != 0.0:
            self.zeroing = False  # steering during the entry sweep takes over
        limit = min(lim.explicit_max_steer_angle, lim.steer_limit)
        if self.zeroing:
            self.aim = ramp(self.aim, 0.0, lim.explicit_max_steer_rate * dt)
            if abs(self.aim) < 1e-3:
                self.aim, self.zeroing = 0.0, False
        else:
            self.aim = _clamp(self.aim + rate * dt, limit)
        for i, angle in enumerate(self.wheel_angle):
            self.wheel_angle[i] = angle_step(angle, self.aim, lim.max_wheel_turn_rate * dt)
        wheel_speed = speed / self.geometry.wheel_radius
        return list(self.wheel_angle), [wheel_speed] * len(self.wheel_angle)


def body_twist_from_wheels(geometry, angles, wheel_speeds):
    """Least squares body motion (vx, vy, omega) from all wheels."""
    rows, rhs = [], []
    for station, angle, speed in zip(geometry.stations, angles, wheel_speeds, strict=True):
        v = speed * geometry.wheel_radius
        rows.append([1.0, 0.0, -station.y])
        rhs.append(v * math.cos(angle))
        rows.append([0.0, 1.0, station.x])
        rhs.append(v * math.sin(angle))
    solution, *_ = np.linalg.lstsq(np.asarray(rows), np.asarray(rhs), rcond=None)
    return float(solution[0]), float(solution[1]), float(solution[2])
