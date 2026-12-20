"""Builds the Bench pages from the rover's configs: the one place that puts their parts together."""

import math
import time
from pathlib import Path

from rover_drive_kinematics.geometry.geometry_loader import GeometryLoader
from rover_node_kit.values.rover_values import RoverValues

from .bench_commands import RunSchedule, SetpointBook, SetpointLimits
from .bench_link import BenchNames, BenchNode
from .board_forms import FORMS_FILE, PAGES_FILE, BoardForms, Box


class BenchParts:
    """The forms and limits of the boards a person may run.

    Example:
        parts = BenchParts(repo / "configs")
        session = parts.session(make, drop)  # a BenchSession; make() may return parts.node()
    """

    def __init__(self, configs):
        limits = RoverValues.limits()
        radius = GeometryLoader.load(GeometryLoader.default_path()).wheel_radius
        self._limits = SetpointLimits(limits["steer_limit"], limits["max_speed"] / radius)
        loops = (
            Box("angle", "deg", math.degrees(self._limits.steer_limit)),
            Box("speed", "rad/s", self._limits.max_wheel_speed),
        )
        self.forms = BoardForms.load(configs, loops)
        bench, pages = BoardForms.read(Path(configs) / FORMS_FILE), BoardForms.read(PAGES_FILE)
        self._messages = {b: bench["forms"][f]["message"] for b, f in bench["boards"].items()}
        node = bench["node"]
        self._names = BenchNames(
            node["run_action"], node["stop_all_service"], pages["goal"], pages["renew"]
        )

    def node(self):
        return BenchNode(self.forms, self._messages, self._names)

    def session(self, make, drop, times=None):
        from up.bench_session import BenchSession, BenchTimes

        return BenchSession(
            self.forms,
            RunSchedule(self.forms),
            SetpointBook(self._limits),
            make,
            drop,
            times or BenchTimes(),
            time.monotonic,
        )
