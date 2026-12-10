"""What the IMU and the wheels say about the ground: slope, slope duty, slip. No ROS.

Each IMU sample updates the slip detector (with the gravity estimate it trusts) and then the slope
estimator (which ignores the accelerometer while the wheels slip). Each loop tick asks for the
slope duty of the drive wheels; an IMU sample older than imu_timeout ramps it to zero. Parked
still on a slope, the calibrator measures k_slope, applied once the rover moves again: changing
the term while parked makes the integrators settle again and the rover creep.
"""

import math

from rover_drive_kinematics.forward.body_fit import BodyFit

from rover_drive_control.dynamic.load.slope_calibrator import SlopeCalibrator
from rover_drive_control.dynamic.load.slope_estimator import SlopeEstimator
from rover_drive_control.dynamic.load.slope_term import SlopeTerm
from rover_drive_control.dynamic.slip.slip_detector import SlipDetector


class Terrain:
    """Example:
    terrain = Terrain(settings, geometry, ("fl", "fr", "bl", "br"))
    terrain.imu(t, gyro, accel, positions, velocities, setpoints)
    duty = terrain.slope(now, positions, dt)  # {"fl_drive": duty, ...}
    """

    def __init__(self, settings, geometry, wheels):
        self.wheels, self.geometry = list(wheels), geometry
        self.r = geometry.wheel_radius
        stations = {w: (st.x, st.y) for w, st in zip(self.wheels, geometry.stations, strict=True)}
        self.estimator = SlopeEstimator(settings.slope_estimator)
        self.term = (
            SlopeTerm(stations, settings.slope_term) if settings.parts["slope_term"] else None
        )
        cal = settings.slope_calibrator
        learn = self.term is not None and cal.enabled
        self.calibrator = SlopeCalibrator(self.wheels, self.term.k_slope, cal) if learn else None
        self.slip = (
            SlipDetector(stations, self.r, settings.slip) if settings.parts["slip"] else None
        )
        self.imu_timeout = settings.slope_term.imu_timeout
        self.t_prev = self.imu_time = self.v_body = self.slip_out = None
        self.pending = False
        self.duty = {}
        self.learned = []  # (old k_slope, new k_slope), for the node to log once

    @property
    def slipping(self):
        return self.slip_out is not None and self.slip_out["any"]

    def imu(self, t, gyro, accel, positions, velocities, setpoints, now=None):
        """One IMU sample at stamp t s (gyro rad/s, accel m/s^2, rover frame). -> ground speeds
        {drive joint: rad/s} from the slip detector, for the guard, or {}."""
        dt = 0.01 if self.t_prev is None else t - self.t_prev  # the first one only starts
        self.t_prev, self.imu_time = t, t if now is None else now
        names = [(f"{w}_steer", f"{w}_drive") for w in self.wheels]
        self.v_body = None
        if all(s in positions and d in velocities for s, d in names):
            angles = [positions[s] for s, _ in names]
            vx, vy, _ = BodyFit.solve(self.geometry, angles, [velocities[d] for _, d in names])
            self.v_body = (vx, vy)
        if not 0.0 < dt <= 0.5:
            return {}
        ground = self._slip(dt, gyro, accel, positions, velocities, setpoints)
        self.estimator.update(dt, gyro, accel, v_body=self.v_body, slipping=self.slipping)
        return ground

    def slope(self, now, positions, dt):
        """{drive joint: duty} of the slope term, or {} without it."""
        if self.term is None:
            return {}
        fresh = self.imu_time is not None and now - self.imu_time < self.imu_timeout
        g = self.estimator.g if (fresh and self.estimator.ready) else None
        out = self.term.compute(g, {w: positions.get(f"{w}_steer") for w in self.wheels}, dt)
        self.duty = {f"{w}_drive": u for w, u in out.items()}
        return self.duty

    def learn(self, dt, setpoints, positions, u):
        """After the loops ran: feed the parked calibration with the duty they settled to."""
        if self.calibrator is None or not self.estimator.ready or self.v_body is None:
            return
        parked = all(abs(setpoints.get(f"{w}_drive", 0.0)) < 1e-3 for w in self.wheels)
        steer = {w: positions[f"{w}_steer"] for w in self.wheels if f"{w}_steer" in positions}
        duty = {w: u[f"{w}_drive"] for w in self.wheels if f"{w}_drive" in u}
        speed = math.hypot(*self.v_body)
        g = self.estimator.g
        if self.calibrator.update(dt, parked, speed, g, steer, duty, slipping=self.slipping):
            self.pending = True
        if self.pending and not parked:
            self.pending = False
            self.learned.append((self.term.k_slope, self.calibrator.k))
            self.term.learned(self.calibrator.k, self.term.cg_height)

    def _slip(self, dt, gyro, accel, positions, velocities, setpoints):
        if self.slip is None:
            return {}
        ws = {w: velocities.get(f"{w}_drive") for w in self.wheels}
        st = {w: positions.get(f"{w}_steer") for w in self.wheels}
        if any(v is None for v in (*ws.values(), *st.values())):
            return {}
        g = self.estimator.g if self.estimator.ready else None
        v_cmd = None
        if setpoints:
            v_cmd = max(abs(setpoints.get(f"{w}_drive", 0.0)) for w in self.wheels) * self.r
        self.slip_out = o = self.slip.update(dt, ws, st, gyro=gyro, accel=accel, g=g, v_cmd=v_cmd)
        return {f"{w}_drive": v / self.r for w, v in o["ground"].items()}

    def reset(self):
        """Start the slope term from zero, as when the loops start running again."""
        if self.term is not None:
            self.term.reset()
