"""What configs/ says of the wheel that is calibrated."""

from dataclasses import dataclass

import yaml
from rover_drive_control.boards.board_settings import WheelBoardSettings
from rover_drive_control.calibration.wheel_calibration import WheelCalibration
from rover_drive_control.estimation.estimation_parameters import EstimationParameters
from rover_node_kit.values.rover_values import RoverValues

TARGET_FILE = "mobility/targets/real_drive.yaml"
WHEELS_FILE = "mobility/calibration/wheels.yaml"
RUNS_FILE = "mobility/calibration/runs.yaml"
BENCH_FILE = "bench/boards.yaml"
MOTORS = ("steer", "drive")


@dataclass(frozen=True)
class WheelConfig:
    """Read from the files wheel_boards runs with, so both give the sensors the same meaning. The
    dicts are keyed by steer and drive.

    Example:
        config = WheelConfig.read(ConfigFiles(), "fr")
        config.numbers["steer"], config.cmd_sign["steer"]
    """

    wheel: str
    numbers: dict  # 1 or 2, as on the board
    cmd_sign: dict
    read_sign: dict
    read_scale: dict
    calibration: WheelCalibration
    steer_counts: float  # quadrature counts of one steering turn
    stop_effort: float  # a smaller effort moves nothing
    bench_action: str

    @classmethod
    def read(cls, files, wheel):
        """files: the ConfigFiles. ValueError or KeyError names what is wrong or missing."""
        values = {}
        for name in (WHEELS_FILE, TARGET_FILE):
            tree = cls._tree(files, name)["wheel_boards"]["ros__parameters"]
            values.update(cls._flat(tree))
        joints = {
            name.removeprefix("joints."): value
            for name, value in values.items()
            if name.startswith("joints.")
        }
        board = WheelBoardSettings.read(values.__getitem__, joints)
        encoders = RoverValues.motors()["encoders"]
        track = EstimationParameters.read(values.__getitem__, values.__contains__, encoders)[wheel]
        numbers = {"steer": board.steer_motor, "drive": board.drive_motor}
        return cls(
            wheel=wheel,
            numbers={motor: int(name.removeprefix("motor")) for motor, name in numbers.items()},
            cmd_sign={motor: board.cmd_sign[f"{wheel}_{motor}"] for motor in MOTORS},
            read_sign={motor: board.read_sign[f"{wheel}_{motor}"] for motor in MOTORS},
            read_scale={motor: board.read_scale[f"{wheel}_{motor}"] for motor in MOTORS},
            calibration=track.calibration,
            steer_counts=track.steer.encoder_counts_per_rev,
            stop_effort=float(values["stop_effort"]),
            bench_action=cls._tree(files, BENCH_FILE)["node"]["run_action"],
        )

    @staticmethod
    def _tree(files, name):
        return yaml.safe_load(files.path(name).read_text(encoding="utf-8"))

    @staticmethod
    def _flat(tree, prefix=""):
        """{dotted name: value} of nested parameters."""
        found = {}
        for key, value in tree.items():
            name = f"{prefix}{key}"
            if isinstance(value, dict):
                found.update(WheelConfig._flat(value, f"{name}."))
            else:
                found[name] = value
        return found
