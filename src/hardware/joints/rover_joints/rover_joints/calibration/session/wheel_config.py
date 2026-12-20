"""What configs/ says of the wheel that is calibrated, read from the files wheel_joints runs with,
so the window and the node give every sensor the same meaning."""

from dataclasses import dataclass

import yaml

from rover_joints.calibration.session.run_settings import RunSettings
from rover_joints.wheels.parameters.estimation_parameters import EstimationParameters
from rover_joints.wheels.wheel_board_settings import WheelBoardSettings

WHEELS_FILE = "joints/mobility/wheels.yaml"
SENSORS_FILE = "joints/mobility/calibration/sensors.yaml"
FILTER_FILE = "joints/mobility/calibration/filter.yaml"
RUNS_FILE = "joints/mobility/calibration/runs.yaml"
BENCH_FILE = "bench/boards.yaml"
NODE = "wheel_joints"
MOTORS = ("steer", "drive")


def flat(tree, prefix=""):
    """{dotted name: value} of nested parameters."""
    found = {}
    for key, value in tree.items():
        name = f"{prefix}{key}"
        if isinstance(value, dict):
            found.update(flat(value, f"{name}."))
        else:
            found[name] = value
    return found


@dataclass(frozen=True)
class WheelConfig:
    """One wheel. The dicts are keyed by steer and drive.

    Example:
        config = WheelConfig.read(ConfigFiles(), "fr")
        config.numbers["steer"], config.cmd_sign["steer"], config.track
    """

    wheel: str
    numbers: dict  # 1 or 2, as on the board
    cmd_sign: dict
    read_sign: dict
    read_scale: dict
    track: object  # the WheelTrackSettings of the wheel
    values: dict  # every parameter of the files, by dotted name
    runs: RunSettings
    bench_action: str
    board: str

    @property
    def calibration(self):
        return self.track.calibration

    @property
    def steer_counts(self):
        """Quadrature counts of one steering turn."""
        return self.track.steer.encoder_counts_per_rev

    @classmethod
    def read(cls, files, wheel):
        """files: the ConfigFiles. ValueError or KeyError names what is wrong or missing."""
        values = {}
        for name in (WHEELS_FILE, SENSORS_FILE, FILTER_FILE):
            values.update(flat(cls._tree(files, name)[NODE]["ros__parameters"]))
        joints = {
            name.removeprefix("joints."): value
            for name, value in values.items()
            if name.startswith("joints.")
        }
        board = WheelBoardSettings.read(values.__getitem__, joints)
        track = EstimationParameters.read(values.__getitem__, values.__contains__)[wheel]
        numbers = {"steer": board.steer_motor, "drive": board.drive_motor}
        return cls(
            wheel=wheel,
            numbers={m: int(name.removeprefix("motor")) for m, name in numbers.items()},
            cmd_sign={m: board.cmd_sign[f"{wheel}_{m}"] for m in MOTORS},
            read_sign={m: board.read_sign[f"{wheel}_{m}"] for m in MOTORS},
            read_scale={m: board.read_scale[f"{wheel}_{m}"] for m in MOTORS},
            track=track,
            values=values,
            runs=RunSettings.read(files.path(RUNS_FILE)),
            bench_action=cls._tree(files, BENCH_FILE)["node"]["run_action"],
            board=wheel,
        )

    @staticmethod
    def _tree(files, name):
        return yaml.safe_load(files.path(name).read_text(encoding="utf-8"))
