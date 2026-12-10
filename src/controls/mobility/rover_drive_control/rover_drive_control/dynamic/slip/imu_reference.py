"""Checks 2 and 3 of the slip detector: the whole rover slipping, from the IMU.

2. The body acceleration the wheels imply (dv/dt + w x v) must match what the IMU measures
   (specific force + gravity). A spin up or a skid makes them disagree at once; blind once the
   slip is steady.
3. A reference speed v_ref integrates the IMU acceleration and is pulled to the wheels only while
   nothing says they slip. During a steady spin the wheels report speed the IMU never saw. The
   integration drifts (1 deg of gravity error is 0.17 m/s^2), so this is trusted for max_latch at
   most; then v_ref starts again from the wheels.
"""

import numpy as np

from rover_drive_control.dynamic.slip.debounce import Debounce


class ImuReference:
    def __init__(self):
        self.reset()

    def reset(self):
        self.acc, self.spd = Debounce(), Debounce()
        self.v_ref = self.v_lp = self.v_prev = self.a_imu_lp = None
        self.latch_t = 0.0

    def filter_wheels(self, v_now, a):
        """The low passed wheel speed, the same filter as the IMU's."""
        if self.v_lp is None:
            self.v_lp = self.v_prev = v_now.copy()
        self.v_prev = self.v_lp.copy()
        self.v_lp = self.v_lp + a * (v_now - self.v_lp)
        if self.v_ref is None:
            self.v_ref = v_now.copy()

    def update(self, s, dt, a, v_now, gyro, accel, g, wheel_flags):
        """-> (vehicle slipping, acceleration mismatch m/s^2)."""
        a_imu = np.array([accel[0] + g[0], accel[1] + g[1]])  # body acceleration
        if self.a_imu_lp is None:
            self.a_imu_lp = a_imu.copy()
        self.a_imu_lp = self.a_imu_lp + a * (a_imu - self.a_imu_lp)
        dv = (self.v_lp - self.v_prev) / dt
        wxv = np.array([-gyro[2] * self.v_lp[1], gyro[2] * self.v_lp[0]])
        mismatch = float(np.hypot(*(dv + wxv - self.a_imu_lp)))
        raw_acc = mismatch > s.accel_thresh
        acc_flag = self.acc(raw_acc, dt, s.on_time, s.off_time)
        rot = np.array([self.v_ref[1] * gyro[2], -self.v_ref[0] * gyro[2]])
        self.v_ref = self.v_ref + (a_imu + rot) * dt
        dspd = float(np.hypot(*(v_now - self.v_ref)))
        raw_spd = dspd > max(s.speed_abs, s.speed_rel * float(np.hypot(*self.v_ref)))
        spd_flag = self.spd(raw_spd, dt, s.on_time, s.off_time)
        veh = acc_flag or spd_flag
        self.latch_t = self.latch_t + dt if veh else 0.0
        if self.latch_t > s.max_latch:  # the integration is no longer trusted: start again
            self.v_ref = v_now.copy()
            self.acc.on = self.spd.on = False
            self.latch_t, veh = 0.0, False
        # pull v_ref to the wheels only while nothing, not even an undebounced condition, says
        # they slip, or the reference would follow the slip
        if not (veh or raw_acc or raw_spd or any(wheel_flags.values())):
            k = dt / (s.ref_tau + dt)
            self.v_ref = self.v_ref + k * (v_now - self.v_ref)
        return veh, mismatch
