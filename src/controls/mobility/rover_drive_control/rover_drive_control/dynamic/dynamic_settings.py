"""The settings of the dynamic mode, from configs/mobility/nodes/dynamic.yaml.

Every value is read, in both modes, so the file is checked like any other. Only the dynamic mode
uses them, and only then are they checked for range.
"""

import math
from dataclasses import dataclass, fields, replace

from rover_drive_control.dynamic.load.disturbance_observer import ObserverSettings
from rover_drive_control.dynamic.load.slope_calibrator import SlopeCalibratorSettings
from rover_drive_control.dynamic.load.slope_estimator import SlopeEstimatorSettings
from rover_drive_control.dynamic.load.slope_term import SlopeTermSettings
from rover_drive_control.dynamic.safety.cbf_settings import CbfSettings
from rover_drive_control.dynamic.safety.park_supervisor import ParkSettings
from rover_drive_control.dynamic.slip.slip_detector import SlipSettings

PARTS = ("slope_term", "steer_observer", "drive_observer", "slip", "guard", "steer_guard")
PARK_KEYS = ("retrace", "speed", "on_ground", "t_ground", "max_distance", "max_time", "quiet_time")


@dataclass(frozen=True)
class DynamicSettings:
    """Example:
    settings = DynamicSettings.read(RequiredSettings(node, "configs/...").read, wheel_radius=0.15)
    settings.parts["guard"]  # True
    """

    parts: dict  # part name -> on
    slope_estimator: SlopeEstimatorSettings
    slope_term: SlopeTermSettings
    slope_calibrator: SlopeCalibratorSettings
    observer: dict  # "steer" and "drive" -> ObserverSettings
    slip: SlipSettings
    guard: dict  # "steer" and "drive" -> CbfSettings
    park: ParkSettings

    @staticmethod
    def names():
        """Every parameter name of the file."""
        out = [f"parts.{p}" for p in PARTS]
        for prefix, cls in DynamicSettings._groups():
            out += [f"{prefix}.{f.name}" for f in fields(cls)]
        return out + [f"park.{k}" for k in PARK_KEYS]

    @staticmethod
    def read(read, wheel_radius):
        """read(name) -> value, as RequiredSettings.read."""
        values = {}
        for prefix, cls in DynamicSettings._groups():
            values[prefix] = cls(**{f.name: read(f"{prefix}.{f.name}") for f in fields(cls)})
        park = {k: read(f"park.{k}") for k in PARK_KEYS}
        return DynamicSettings(
            parts={p: bool(read(f"parts.{p}")) for p in PARTS},
            slope_estimator=values["slope_estimator"],
            slope_term=values["slope_term"],
            slope_calibrator=values["slope_calibrator"],
            observer={k: values[f"observer.{k}"] for k in ("steer", "drive")},
            slip=values["slip"],
            guard={k: values[f"guard.{k}"] for k in ("steer", "drive")},
            park=ParkSettings(
                retrace=bool(park["retrace"]),
                speed=park["speed"] / wheel_radius,
                on_ground=park["on_ground"],
                t_ground=park["t_ground"],
                max_travel=park["max_distance"] / wheel_radius,
                max_time=park["max_time"],
                quiet_time=park["quiet_time"],
            ),
        )

    @staticmethod
    def scaled(gains, observed, ki_scale):
        """The PID's ki times ki_scale on a loop with an observer, which removes steady errors."""
        return replace(gains, ki=gains.ki * ki_scale) if observed else gains

    def problems(self):
        """Values the dynamic mode cannot run with, by name: not a number, negative or NaN."""
        out = []
        for prefix, value in self._flat():
            if isinstance(value, bool):
                continue
            if not isinstance(value, int | float) or math.isnan(value) or value < 0.0:
                out.append(f"{prefix} must be a number, not negative: {value}")
        for kind, g in self.guard.items():
            if g.i_cont <= 0.0 or g.i_peak < g.i_cont:
                out.append(f"guard.{kind}: needs 0 < i_cont <= i_peak")
            if kind == "drive" and g.b0 <= 0.0:
                out.append("guard.drive.b0 must be above 0")
        for kind, o in self.observer.items():
            if self.parts[f"{kind}_observer"] and o.b0 <= 0.0:
                out.append(f"observer.{kind}.b0 must be above 0")
        return out

    def _flat(self):
        for prefix, cls in self._groups():
            group = self._group(prefix)
            for f in fields(cls):
                yield f"{prefix}.{f.name}", getattr(group, f.name)

    def _group(self, prefix):
        head, _, kind = prefix.partition(".")
        value = getattr(self, head)
        return value[kind] if kind else value

    @staticmethod
    def _groups():
        return (
            ("slope_estimator", SlopeEstimatorSettings),
            ("slope_term", SlopeTermSettings),
            ("slope_calibrator", SlopeCalibratorSettings),
            ("observer.steer", ObserverSettings),
            ("observer.drive", ObserverSettings),
            ("slip", SlipSettings),
            ("guard.steer", CbfSettings),
            ("guard.drive", CbfSettings),
        )
