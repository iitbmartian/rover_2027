"""The settings of the safety filter, one per loop kind."""

from dataclasses import dataclass


@dataclass(frozen=True)
class CbfSettings:
    """configs/mobility/nodes/dynamic.yaml, groups guard.drive and guard.steer.

    b0 and a come from the tuner's drive fit (K / tau and 1 / tau); the ratings from the motor's
    data, see docs/hardware/motors.md.
    """

    i_cont: float  # A, continuous rating
    i_peak: float  # A, short time rating
    tau_th: float  # s, thermal time constant
    rollaway: bool  # the roll-away rule (drive only)
    b0: float  # rad/s^2 per unit duty
    a: float  # 1/s
    alpha_r: float  # 1/s, how fast the roll-away barrier may shrink
    w_back: float  # rad/s, allowed backwards against the command
    wo: float  # rad/s, bandwidth of the speed and load observer
    move_min: float  # rad/s, a drive setpoint that counts as asked to move
    err_min: float  # rad, a steering error that counts as asked to move
    bind_tol: float  # duty, this close to a window edge counts as binding
    progress_frac: float  # progress under this share of the command counts as none
    t_progress: float  # s, averaging time of the progress
    t_report: float  # s of binding without progress before "limited"
    t_conflict: float  # s of conflict before "overload"
    use_measured: bool  # heat from the boards' current sensors while they are fresh
    meas_tau: float  # s, low pass on |measured current|
    meas_timeout: float  # s, an older reading falls back to the model
    k_tau: float  # s, filter of the measured / modelled ratio
    k_min_current: float  # A, below this model current the ratio is not learned
    xcheck_abs: float  # A, measured and modelled may differ by this
    xcheck_rel: float  # or by this share of the model
    xcheck_time: float  # s, for this long before a mismatch is reported
    traction: bool  # the traction rule (drive, with a ground speed)
    lambda_max: float  # slip ratio allowed at speed
    dw_min: float  # rad/s over the ground allowed near standstill
    alpha_t: float  # 1/s, how fast the traction barrier may shrink
    ground_timeout: float  # s, an older ground speed turns the rule off
    t_slip_report: float  # s of sliding back before "slipping, cannot hold"
    w_stall: float  # rad/s, a parked drive slower than this is not turning
    heat_hold: float  # heat at which a parked hold above i_cont is flagged
    t_hold: float  # s of that before HOLD_HOT
