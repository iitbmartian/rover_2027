"""The settings of one loop kind's tuning run, from configs/mobility/nodes/autotune.yaml.

Groups drive.gate and steer.gate hold the gate, drive.excitation and steer.excitation the
identification run. Every value is read; a missing one stops the node by name.
"""

import math
from dataclasses import dataclass, fields

BOUNDED = ("kp", "ki", "kd", "kv", "kr", "ks")  # gains a candidate may change, x the default
LADDERS = ("ti_first", "tc_first")
TI_RULES = ("simc", "slow", "slower")


@dataclass(frozen=True)
class TuneSettings:
    ts: float  # s, sample time of the logs and of the model
    max_delay: float  # s, upper end of the delay search
    tc_ratios: tuple  # closed loop time constant / effective delay, stiffest first
    ti_rules: tuple  # integral strength, strongest first: simc, slow, slower
    ladder: str  # ti_first: every tc with the strongest integral first; tc_first: the reverse
    tc_min: float  # s, floor of the closed loop time constant
    r2_min: float  # held out fit quality
    bound_hi_consistent: float  # upper bound for a joint refused by it alone, model consistent
    r2_consistent: float  # and fitted at least this well
    cond_max: float  # largest condition number of the fit
    snr_min: float  # std of the record over the noise at rest
    ms_max: float  # peak sensitivity on the model
    ms_max_perturbed: float  # and on the perturbed model
    k_perturb: float  # plant gain factor of the perturbed model
    theta_perturb: float  # delay factor of the perturbed model
    jitter: float  # s, measured feedback jitter (p95) added to its delay, 0: not measured
    nonlinear_gain_margin: float  # > 1: reject a sustained oscillation at the gains x this
    overshoot_max: float  # share of the move
    overshoot_abs_max: float  # > 0: judge overshoot in units instead (steering, rad)
    bounds: dict  # gain -> (low, high) x the present gain
    ks_abs_max: float  # duty, largest ks and kf
    friction_eps: float  # rad/s
    verify_amp: float  # rad/s (drive) or rad (steering) of the check move
    verify_hold: float  # s
    verify_rate: float  # setpoint ramp rate, .inf is a step
    verify_band_abs: float  # settling band, units
    hold_jitter_max: float  # > 0: parked back-and-forth limit (steering, rad)
    hold_check_time: float  # s parked in that check
    use_derivative: bool  # D for an integrating loop whose lag clearly exceeds its delay
    two_dof: bool  # set the 2-DOF reference from the identified delay and lag
    friction_ff: bool  # steering: kf from the identified friction
    predictor: bool  # drive: Smith predictor on the identified delay
    kf_frac: float  # kf = this x the identified friction
    kf_band: float  # rad, no friction push inside this error

    @staticmethod
    def names(loop):
        out = []
        for f in fields(TuneSettings):
            if f.name == "bounds":
                out += [f"{loop}.gate.bounds.{g}" for g in BOUNDED]
            else:
                out.append(f"{loop}.gate.{f.name}")
        return out

    @staticmethod
    def read(read, loop):
        values = {}
        for f in fields(TuneSettings):
            if f.name == "bounds":
                values["bounds"] = {
                    g: tuple(float(v) for v in read(f"{loop}.gate.bounds.{g}")) for g in BOUNDED
                }
            else:
                values[f.name] = read(f"{loop}.gate.{f.name}")
        values["tc_ratios"] = tuple(float(v) for v in values["tc_ratios"])
        values["ti_rules"] = tuple(str(v) for v in values["ti_rules"])
        if values["verify_rate"] <= 0.0:
            values["verify_rate"] = math.inf
        return TuneSettings(**values)

    def problems(self, loop):
        out = []
        if self.ladder not in LADDERS:
            out.append(f"{loop}.gate.ladder must be one of {LADDERS}")
        if not self.ti_rules or any(r not in TI_RULES for r in self.ti_rules):
            out.append(f"{loop}.gate.ti_rules must be taken from {TI_RULES}")
        if not self.tc_ratios or min(self.tc_ratios) <= 0.0:
            out.append(f"{loop}.gate.tc_ratios must be above 0")
        if not self.ts > 0.0 or not self.max_delay > 0.0:
            out.append(f"{loop}.gate.ts and max_delay must be above 0")
        for g, (lo, hi) in self.bounds.items():
            if not 0.0 <= lo <= hi:
                out.append(f"{loop}.gate.bounds.{g} must be [low, high] with 0 <= low <= high")
        return out


@dataclass(frozen=True)
class ExcitationSettings:
    """configs/mobility/nodes/autotune.yaml, groups drive.excitation and steer.excitation."""

    amps: tuple  # rad/s (drive) or rad (steering) of the legs
    rates: tuple  # rad/s ramp rate of each steering leg; drive: empty
    hold: float  # s per leg
    max_amp: float  # largest amplitude
    rate: float  # drive: setpoint ramp rate, 0 is a step
    max_track_error: float  # abort when the joint lags its setpoint by more

    @staticmethod
    def names(loop):
        return [f"{loop}.excitation.{f.name}" for f in fields(ExcitationSettings)]

    @staticmethod
    def read(read, loop):
        values = {f.name: read(f"{loop}.excitation.{f.name}") for f in fields(ExcitationSettings)}
        values["amps"] = tuple(float(v) for v in values["amps"])
        values["rates"] = tuple(float(v) for v in values["rates"])
        return ExcitationSettings(**values)
