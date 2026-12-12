"""The settings of a tuning run itself, from configs/mobility/nodes/autotune.yaml."""

from dataclasses import dataclass

WHEELS = ("fr", "fl", "br", "bl")

TOP = ("update_rate", "wheels", "apply", "verify", "verify_baseline", "loops", "max_duration")
TOP += ("wait_timeout", "precheck_time", "sat_abort_time", "consistency_tol")
TOP += ("drive_common_mode", "observer_gate", "output_dir", "domain")


@dataclass(frozen=True)
class RunOptions:
    ts: float  # s, 1 / update_rate
    wheels: tuple  # fr, fl, br, bl: the wheels to tune
    apply: bool  # false: identify and report only
    verify: bool
    verify_baseline: bool
    loops: tuple  # drive, steer
    max_duration: float  # s
    wait_timeout: float  # s
    precheck_time: float  # s
    sat_abort_time: float  # s
    consistency_tol: float
    drive_common: bool
    observer_gate: bool
    observer_settings: object  # ObserverGateSettings
    wheel_radius: float  # m

    @staticmethod
    def problems(values):
        out = []
        if not values["update_rate"] > 0.0:
            out.append("update_rate must be above 0")
        wheels = list(values["wheels"])
        if not wheels or len(set(wheels)) != len(wheels) or any(w not in WHEELS for w in wheels):
            out.append(f"wheels must be taken from {', '.join(WHEELS)}, each once: {wheels}")
        loops = list(values["loops"])
        if not loops or any(lp not in ("drive", "steer") for lp in loops):
            out.append(f"loops must be taken from drive, steer: {loops}")
        for name in ("max_duration", "wait_timeout", "precheck_time", "sat_abort_time"):
            if not values[name] > 0.0:
                out.append(f"{name} must be above 0")
        return out
