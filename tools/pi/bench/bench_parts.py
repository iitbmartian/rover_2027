"""Builds the Bench from the rover's configs: the one place that puts its parts together."""

import math
import time

from rover_configs import ConfigLoader
from rover_drive_kinematics.geometry.geometry_loader import GeometryLoader
from rover_node_kit.values.rover_values import RoverValues

from .bench_commands import RunSchedule, SetpointBook, SetpointLimits
from .bench_link import BenchNode
from .board_forms import ArmSigns, BoardForms, Box
from .command_signs import CommandSigns
from .wheel_frames import WheelFrames


class BenchParts:
    """The forms, limits and frames of the boards a person may run.

    Example:
        parts = BenchParts(repo / "configs", max_wheel_duty=None)
        session = parts.session(make, drop)  # a BenchSession; make() may return parts.node()
    """

    def __init__(self, configs, max_wheel_duty=None, boards=None):
        """boards: only these, None for all of configs/bench/boards.yaml."""
        self._configs = configs
        limits = RoverValues.limits()
        radius = GeometryLoader.load(GeometryLoader.default_path()).wheel_radius
        self._limits = SetpointLimits(limits["steer_limit"], limits["max_speed"] / radius)
        loops = (
            Box("angle", "deg", math.degrees(self._limits.steer_limit)),
            Box("speed", "rad/s", self._limits.max_wheel_speed),
        )
        forms = BoardForms.load(configs, max_wheel_duty, loops)
        self.forms = {b: f for b, f in forms.items() if boards is None or b in boards}
        config = ConfigLoader(configs).load()
        self._frames = {b: WheelFrames(config, b) for b, f in self.forms.items() if f.loops}

    def node(self):
        return BenchNode(
            self.forms, self._frames, CommandSigns.load(), ArmSigns.load(self._configs)
        )

    def session(self, make, drop, times=None):
        from up.bench_session import BenchSession, BenchTimes

        return BenchSession(
            self.forms,
            RunSchedule(self.forms, BoardForms.zero_frames(self._configs)),
            SetpointBook(self._limits),
            make,
            drop,
            times or BenchTimes(),
            time.monotonic,
        )
