"""The settings the harness runs with: the rover's own files, read as the nodes read them."""

from dataclasses import replace
from pathlib import Path

import yaml
from rover_configs import ConfigFiles
from rover_drive_control.dynamic.dynamic_loops import DynamicLoops
from rover_drive_control.dynamic.dynamic_settings import DynamicSettings
from rover_drive_control.dynamic.node.dynamic_mode import DynamicMode
from rover_drive_control.dynamic.safety.park_supervisor import ParkSupervisor
from rover_drive_control.loops.wheel_controller import WheelController
from rover_drive_control.pid.pid_gains import PidGains

WHEEL_RADIUS = 0.14985  # m, rover_kinematics.yaml


def flat(params):
    out = {}

    def walk(prefix, value):
        if isinstance(value, dict):
            for k, v in value.items():
                walk(f"{prefix}.{k}" if prefix else k, v)
        else:
            out[prefix] = value

    walk("", params)
    return out


class HarnessSettings:
    """Reads configs/mobility/nodes/*.yaml. Holds no state."""

    @staticmethod
    def block(name, node):
        path = ConfigFiles().path(f"mobility/nodes/{name}.yaml")
        return yaml.safe_load(Path(path).read_text())[node]["ros__parameters"]

    @staticmethod
    def dynamic():
        values = flat(HarnessSettings.block("dynamic", "wheel_controller"))
        return DynamicSettings.read(values.__getitem__, wheel_radius=WHEEL_RADIUS)

    @staticmethod
    def gains(kind, slow_feedback=False):
        """The loop gains of loops.yaml; with slow_feedback the lower ones of the real rover."""
        g = HarnessSettings.block("loops", "wheel_controller")[kind]
        fields = {k: v for k, v in g.items() if k in PidGains.__dataclass_fields__}
        gains = PidGains(**fields)
        if slow_feedback and kind == "drive":  # real_drive.yaml: 20 Hz data
            gains = replace(gains, kp=0.05, ki=0.3, ks=0.0)
        return gains

    @staticmethod
    def guarded_wheel(s, slow_feedback=False):
        """(DynamicLoops, ParkSupervisor) of one wheel "fl", with the guard and the supervisor."""
        loops = WheelController(
            ("fl",), HarnessSettings.gains("steer"), HarnessSettings.gains("drive", slow_feedback)
        )
        guard = DynamicMode.make_guard(s)
        guard.motors = {j: m for j, m in guard.motors.items() if j.startswith("fl_")}
        guard.j = {j: g for j, g in guard.j.items() if j in guard.motors}
        park = ParkSupervisor(("fl",), s.park)
        return DynamicLoops(loops, ("fl",), guard=guard, park=park), park
