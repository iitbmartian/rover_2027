"""Turn a wanted motion into four steering angles and wheel speeds.

Ackermann, crab and spot ask for a body motion and solve each wheel from one velocity field,
v_wheel = v_body + omega x r, so there is no singularity at zero speed. The solved wheel angle is
rate limited per wheel, because ramping vx and vy alone can swing it through 90 degrees in one step
and kick the chassis. The angle is folded to itself or its reverse (rolling backwards), whichever is
closer to where the wheel is now, before the rate limit, so crossing 90 degrees never jumps. The
wheel is driven at the part of the wanted velocity that lies along where it points now.

Explicit and explicit PID aim all four wheels together: the yaw command is a steering rate that is
integrated into one shared angle, and the speed command is the wheel speed. Nothing works out where
the rover will go.
"""

import math
from dataclasses import dataclass

from rover_kinematics.ramps import angle_ramp, ramp

MODES = ("ackermann", "crab", "spot", "explicit", "explicit_pid")
AIMED_MODES = ("explicit", "explicit_pid")


@dataclass
class Limits:
    max_speed: float = 1.0  # m/s
    min_turn_radius: float = 0.8  # m, tightest arc
    max_steer_angle: float = 1.5708  # rad
    max_yaw_rate: float = 1.0  # rad/s, ackermann and crab, sets the steer ramp
    max_spin_rate: float = 0.7854  # rad/s, spot
    max_wheel_turn_rate: float = 2.0  # rad/s, how fast a solved wheel angle may change
    explicit_max_steer_angle: float = 1.5708  # rad, clamp on the shared aim
    explicit_max_steer_rate: float = 1.0  # rad/s, ceiling on the sweep
    speed_ramp_time: float = 1.2  # s, standstill to full speed
    steer_ramp_time: float = 0.8  # s, lock to lock


class DriveSolver:
    """Holds the ramped command and where the wheels are pointed, between steps."""

    def __init__(self, geometry, mode="ackermann"):
        self.geometry = geometry
        self.mode = mode if mode in MODES else "ackermann"
        self.have = [0.0, 0.0, 0.0]  # ramped vx, vy, omega
        self.wheel_angle = [0.0, 0.0, 0.0, 0.0]
        self.last_fl_angle = 0.0
        self.steer_aim = 0.0  # the shared angle of the aimed modes
        self.zeroing = False

    def set_mode(self, name):
        """Change mode. Entering an aimed mode starts from the front left wheel and sweeps straight.

        Four wheels at four angles cannot be one aim, so the others match the front left once and
        all sweep home, instead of snapping.
        """
        if name in AIMED_MODES and self.mode not in AIMED_MODES:
            self.steer_aim = self.last_fl_angle
            self.zeroing = True
        self.mode = name

    def step(self, want, limits, dt):
        """Advance by dt toward want = (vx, vy, omega). Returns (steer angles, wheel speeds).

        Angles are in rad and speeds in rad/s, in the order FL, FR, BL, BR, with each joint's sign.
        """
        want = [v if math.isfinite(v) else 0.0 for v in want]
        top = limits.max_speed
        line_step = top / max(0.01, limits.speed_ramp_time) * dt
        # the yaw ramp covers the range of the mode that is driving
        yaw_range = limits.max_spin_rate if self.mode == "spot" else limits.max_yaw_rate
        yaw_step = 2.0 * yaw_range / max(0.01, limits.steer_ramp_time) * dt
        for axis in (0, 1):
            self.have[axis] = ramp(self.have[axis], max(-top, min(top, want[axis])), line_step)

        if self.mode in AIMED_MODES:
            self.have[2] = 0.0  # a sweep must not leak out as a yaw command after a mode change
            return self._aimed(self.have[0], want[2], limits, dt)

        self.have[2] = ramp(self.have[2], want[2], yaw_step)
        return self._solved(limits, dt)

    def _wheel_velocity(self, station, limits):
        vx, vy, omega = self.have
        if self.mode == "crab":
            return vx, vy
        if self.mode == "spot":
            spin = max(-limits.max_spin_rate, min(limits.max_spin_rate, omega))
            return -spin * station.y, spin * station.x
        # Ackermann caps curvature, not yaw rate, so the arc is reachable at any speed
        cap = abs(vx) / max(1e-6, limits.min_turn_radius)
        w = max(-cap, min(cap, omega))
        return vx - w * station.y, w * station.x

    def _solved(self, limits, dt):
        angles, speeds = [], []
        for i, station in enumerate(self.geometry.stations):
            wx, wy = self._wheel_velocity(station, limits)
            raw = math.atan2(wy, wx)
            current = self.wheel_angle[i]
            diff = (raw - current + math.pi) % (2 * math.pi) - math.pi
            if diff > math.pi / 2:
                target = raw - math.pi
            elif diff < -math.pi / 2:
                target = raw + math.pi
            else:
                target = raw
            lim = limits.max_steer_angle
            step = limits.max_wheel_turn_rate * dt
            angle = max(-lim, min(lim, angle_ramp(current, target, step)))
            self.wheel_angle[i] = angle
            speed = wx * math.cos(angle) + wy * math.sin(angle)
            if i == 0:
                self.last_fl_angle = angle
            angles.append(station.steer_sign * angle)
            speeds.append(station.drive_sign * speed / self.geometry.wheel_radius)
        return angles, speeds

    def _aimed(self, speed, rate, limits, dt):
        lim = limits.explicit_max_steer_angle
        top_rate = limits.explicit_max_steer_rate
        rate = max(-top_rate, min(top_rate, rate))
        if rate != 0.0:
            self.zeroing = False  # steering during the entry sweep takes over
        if self.zeroing:
            self.steer_aim = ramp(self.steer_aim, 0.0, top_rate * dt)
            if abs(self.steer_aim) < 1e-3:
                self.steer_aim = 0.0
                self.zeroing = False
        else:
            self.steer_aim = max(-lim, min(lim, self.steer_aim + rate * dt))
        self.last_fl_angle = self.steer_aim
        self.wheel_angle = [self.steer_aim] * 4  # so a later mode sweeps from here
        angles = [s.steer_sign * self.steer_aim for s in self.geometry.stations]
        speeds = [s.drive_sign * speed / self.geometry.wheel_radius for s in self.geometry.stations]
        return angles, speeds
