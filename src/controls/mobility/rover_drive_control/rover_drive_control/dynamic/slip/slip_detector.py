"""Do the wheels tell the truth about how the rover moves?

When a wheel spins or skids, everything that trusts wheel speed is fooled: the slope estimator,
the parked calibration, odometry and the speed loops. Three checks, each catching what the others
miss:
1. Rigid body (one wheel): each wheel's ground velocity w r (cos d, sin d) must fit one rigid
   motion (vx, vy, wz) of the chassis; a wheel far from the least squares fit slips. Blind when
   all four slip together.
2. and 3. The whole rover, from the IMU: imu_reference.py. They need the gravity estimate.
Also a slip ratio and ground speed per wheel against the reference, and "stuck": driven, while
the reference shows no progress along the wheels' direction during a vehicle slip, latched until
the wheels stop (the IMU reference drifts within seconds).
"""

import math
from dataclasses import dataclass

import numpy as np

from rover_drive_control.dynamic.slip.debounce import Debounce
from rover_drive_control.dynamic.slip.imu_reference import ImuReference


@dataclass(frozen=True)
class SlipSettings:
    """configs/mobility/nodes/dynamic.yaml, group slip."""

    resid_abs: float  # m/s, a wheel this far from the rigid fit slips (check 1)
    resid_rel: float  # or this share of the body speed, whichever is larger
    accel_thresh: float  # m/s^2, check 2
    speed_abs: float  # m/s, check 3: wheels this far from v_ref
    speed_rel: float  # or this share of |v_ref|
    filter_tau: float  # s, the same low pass on the IMU and the wheel acceleration
    ref_tau: float  # s, how fast v_ref follows the wheels without slip
    on_time: float  # s, a condition holds this long to raise a flag
    off_time: float  # s, and is clear this long to drop it
    max_latch: float  # s, check 3 is trusted this long at most
    stuck_cmd: float  # m/s, driven at least this fast
    stuck_progress: float  # while the progress is below this share of the wheel speed
    stuck_time: float  # s, for this long during a vehicle slip: stuck


class SlipDetector:
    """Example:
    slip = SlipDetector({"fl": (0.4, 0.3), ...}, wheel_radius=0.15, settings=settings)
    out = slip.update(dt, {"fl": 2.0, ...}, {"fl": 0.0, ...}, gyro, accel, g, v_cmd=0.3)
    out["any"]
    """

    def __init__(self, stations, wheel_radius, settings):
        self.st = dict(stations)  # {wheel: (x, y)}
        self.r = wheel_radius
        self.s = settings
        rows = []
        for x, y in self.st.values():
            rows += [[1.0, 0.0, -y], [0.0, 1.0, x]]
        self.m = np.asarray(rows)
        self.mp = np.linalg.pinv(self.m)
        self.reference = ImuReference()
        self.reset()

    def reset(self):
        self.wheel = {w: Debounce() for w in self.st}
        self.reference.reset()
        self.stuck_t, self.stuck = 0.0, False
        self.out = dict(
            wheel=dict.fromkeys(self.st, False),
            vehicle=False,
            any=False,
            stuck=False,
            v_ref=(0.0, 0.0),
            v_wheels=(0.0, 0.0),
            resid={},
            accel_mismatch=0.0,
            ratio={},
            ground={},
        )

    def update(self, dt, wheel_speed, steer, gyro=None, accel=None, g=None, v_cmd=None):
        """wheel_speed {wheel: rad/s}, steer {wheel: rad}; gyro, accel and g in the rover frame
        or None; v_cmd m/s commanded, for the stuck check. -> dict, also kept as .out."""
        s = self.s
        if not dt > 0.0 or any(w not in wheel_speed or w not in steer for w in self.st):
            return self.out
        vw = []
        for w in self.st:
            v = wheel_speed[w] * self.r
            vw += [v * math.cos(steer[w]), v * math.sin(steer[w])]
        vw = np.asarray(vw)
        sol = self.mp @ vw
        resid = (vw - self.m @ sol).reshape(-1, 2)
        vx, vy, wz = (float(x) for x in sol)
        speed = math.hypot(vx, vy)
        flags, res_out = {}, {}
        for i, w in enumerate(self.st):
            r = float(np.hypot(*resid[i]))
            res_out[w] = r
            slipping = r > max(s.resid_abs, s.resid_rel * speed)
            flags[w] = self.wheel[w](slipping, dt, s.on_time, s.off_time)
        a = dt / (s.filter_tau + dt)
        v_now = np.array([vx, vy])
        ref = self.reference
        ref.filter_wheels(v_now, a)
        veh, mismatch = False, 0.0
        if accel is not None and g is not None and gyro is not None:
            veh, mismatch = ref.update(s, dt, a, v_now, gyro, accel, g, flags)
        else:
            ref.v_ref = v_now.copy()
        ratio, ground = self._ground(wheel_speed, steer, wz)
        self._stuck(dt, v_cmd, speed, v_now, veh)
        self.out = dict(
            wheel=flags,
            vehicle=veh,
            any=veh or any(flags.values()) or self.stuck,
            stuck=self.stuck,
            v_ref=tuple(ref.v_ref),
            v_wheels=(vx, vy),
            resid=res_out,
            accel_mismatch=mismatch,
            ratio=ratio,
            ground=ground,
        )
        return self.out

    def _ground(self, wheel_speed, steer, wz):
        """({wheel: slip ratio}, {wheel: m/s ground speed along its rolling direction})."""
        v_ref = self.reference.v_ref
        ratio, ground = {}, {}
        vr = float(np.hypot(*v_ref))
        for w, (x, y) in self.st.items():
            d = np.array([math.cos(steer[w]), math.sin(steer[w])])
            ground[w] = float((v_ref + wz * np.array([-y, x])) @ d)
            ratio[w] = (wheel_speed[w] * self.r - ground[w]) / max(vr, 0.1)
        return ratio, ground

    def _stuck(self, dt, v_cmd, speed, v_now, veh):
        s = self.s
        cmd = abs(v_cmd) if v_cmd is not None else speed
        if not (cmd > s.stuck_cmd and speed > s.stuck_cmd):
            self.stuck_t, self.stuck = 0.0, False
            return
        progress = float(self.reference.v_ref @ (v_now / speed)) / speed
        self.stuck_t = self.stuck_t + dt if (veh and progress < s.stuck_progress) else 0.0
        if self.stuck_t > s.stuck_time:
            self.stuck = True
