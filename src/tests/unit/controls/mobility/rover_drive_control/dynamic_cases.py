"""Settings and a joint plant for the dynamic mode's tests (a helper, not a test).

The settings are the values the parts were checked with in the research code, not the rover's
file: a test of a part does not change when the rover is tuned.
"""

import dataclasses
import math

from rover_drive_control.dynamic.load.disturbance_observer import ObserverSettings
from rover_drive_control.dynamic.load.slope_calibrator import SlopeCalibratorSettings
from rover_drive_control.dynamic.load.slope_estimator import SlopeEstimatorSettings
from rover_drive_control.dynamic.load.slope_term import SlopeTermSettings
from rover_drive_control.dynamic.safety.cbf_settings import CbfSettings
from rover_drive_control.dynamic.safety.motor_heat import MotorElectrics
from rover_drive_control.dynamic.slip.slip_detector import SlipSettings

STATIONS = {"fl": (0.5, 0.4), "fr": (0.5, -0.4), "bl": (-0.5, 0.4), "br": (-0.5, -0.4)}
ESTIMATOR = SlopeEstimatorSettings(
    tau=1.0,
    filter_tau=0.1,
    still_speed=0.03,
    still_trust=0.5,
    still_mag_tol=0.03,
    still_tau=1.0,
    still_time=1.0,
    still_jump=0.5,
    max_mismatch=0.15,
    max_accel=3.0,
    start_speed=0.05,
)
TERM = SlopeTermSettings(
    k_slope=0.0,
    cg_height=0.0,
    max_duty=0.3,
    deadband=0.02,
    rate_limit=1.0,
    min_share=0.25,
    imu_timeout=0.2,
)
CALIBRATOR = SlopeCalibratorSettings(
    enabled=True,
    min_slope_deg=8.0,
    still_speed=0.01,
    settle_time=1.5,
    sample_time=2.0,
    max_steer_dev=0.15,
    alpha=0.5,
    k_low=0.5,
    k_high=2.0,
)
OBSERVER = ObserverSettings(
    b0=100.0,
    tau=0.0,
    wo=20.0,
    out_limit=0.5,
    rate_limit=2.0,
    hold_band=0.0,
    hold_cap=math.inf,
    ki_scale=0.25,
)
SLIP = SlipSettings(
    resid_abs=0.12,
    resid_rel=0.25,
    accel_thresh=1.2,
    speed_abs=0.12,
    speed_rel=0.25,
    filter_tau=0.1,
    ref_tau=0.3,
    on_time=0.1,
    off_time=0.4,
    max_latch=3.0,
    stuck_cmd=0.08,
    stuck_progress=0.2,
    stuck_time=0.8,
)
GUARD = CbfSettings(
    i_cont=10.0,
    i_peak=30.0,
    tau_th=60.0,
    rollaway=True,
    b0=80.0,
    a=5.0,
    alpha_r=3.0,
    w_back=0.4,
    wo=15.0,
    move_min=0.2,
    err_min=0.05,
    bind_tol=0.02,
    progress_frac=0.25,
    t_progress=3.0,
    t_report=2.0,
    t_conflict=0.3,
    use_measured=True,
    meas_tau=0.2,
    meas_timeout=0.3,
    k_tau=5.0,
    k_min_current=1.0,
    xcheck_abs=2.0,
    xcheck_rel=0.5,
    xcheck_time=3.0,
    traction=True,
    lambda_max=0.3,
    dw_min=1.5,
    alpha_t=15.0,
    ground_timeout=0.3,
    t_slip_report=1.0,
    w_stall=0.3,
    heat_hold=0.9,
    t_hold=1.0,
)
MOTOR = MotorElectrics(v_bus=24.0, resistance=0.5, ke=0.03, gear_ratio=50.0)


def replaced(settings, **changes):
    return dataclasses.replace(settings, **changes)


class JointPlant:
    """One joint on a voltage driven motor: J w' = torque - b w - coulomb sign(w) + load."""

    def __init__(self, inertia, viscous=0.5, coulomb=2.0, motor=MOTOR, kt=0.03):
        self.j, self.b, self.c, self.m, self.kt = inertia, viscous, coulomb, motor, kt
        self.pos = self.vel = 0.0

    def step(self, u, dt, load_torque=0.0):
        u = max(-1.0, min(1.0, u))
        m = self.m
        tau = m.gear_ratio * self.kt * (u * m.v_bus - m.ke * m.gear_ratio * self.vel) / m.resistance
        tau = max(-150.0, min(150.0, tau)) + load_torque
        if abs(self.vel) < 1e-3 and abs(tau) <= self.c:
            self.vel = 0.0
            return
        v0 = self.vel
        friction = self.b * v0 + math.copysign(self.c, v0 if v0 != 0.0 else tau)
        self.vel += (tau - friction) / self.j * dt
        if v0 != 0.0 and self.vel * v0 < 0.0 and abs(tau) <= self.c:
            self.vel = 0.0
        self.pos += self.vel * dt
