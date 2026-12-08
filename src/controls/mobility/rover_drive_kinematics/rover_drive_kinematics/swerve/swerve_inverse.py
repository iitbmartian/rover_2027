"""Inverse kinematics: one velocity field, v_wheel = v_body + omega x r, to angles and speeds."""

import math

from rover_drive_kinematics.angles.wrap import Angles
from rover_drive_kinematics.swerve.steer_fold import SteerFold


class SwerveInverse:
    """Body motion to wheel angles and speeds for a geometry and its limits.

    Example:
        inverse = SwerveInverse(geometry, SwerveLimits())
        motion = inverse.body_motion("ackermann", [0.5, 0.0, 0.2])
        angles, speeds = inverse.step(motion, [0.0] * 4, 0.02)
    """

    def __init__(self, geometry, limits):
        self._geometry = geometry
        self._limits = limits

    def body_motion(self, mode, command):
        """The (vx, vy, omega) that the mode takes from the ramped command."""
        vx, vy, omega = command
        if mode == "crab":
            return vx, vy, 0.0
        if mode == "spot":
            return 0.0, 0.0, omega
        # ackermann caps curvature, so the arc is reachable at any speed
        cap = abs(vx) / max(1e-6, self._limits.min_turn_radius)
        return vx, 0.0, SteerFold.within(omega, cap)

    def step(self, motion, wheel_angle, dt):
        """Turn the wheels toward motion for dt, updating wheel_angle in place.

        Returns (angles rad, speeds rad/s).
        """
        vx, vy, omega = motion
        lim = self._limits
        angles, speeds = [], []
        for i, station in enumerate(self._geometry.stations):
            wx, wy = vx - omega * station.y, vy + omega * station.x
            current = wheel_angle[i]
            if math.hypot(wx, wy) < lim.hold_epsilon:
                target = current  # nothing asked of this wheel: hold, do not snap
            else:
                target = SteerFold.fold(math.atan2(wy, wx), current, lim.steer_limit)
            angle = Angles.step(current, target, lim.max_wheel_turn_rate * dt)
            angle = SteerFold.within(angle, lim.steer_limit)
            wheel_angle[i] = angle
            # the part of the wanted velocity along where the wheel points now
            speed = wx * math.cos(angle) + wy * math.sin(angle)
            angles.append(angle)
            speeds.append(speed / self._geometry.wheel_radius)
        return angles, speeds
