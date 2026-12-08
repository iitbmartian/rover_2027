"""Read config/common.yaml and config/boards/<wheel>.yaml into a WheelConfig.

Needs python3-yaml, and ament_index_python unless the caller names the folders. A missing value
stops the load with the key and the file.
"""

from pathlib import Path

import yaml

from rover_wheel_boards.board_config import (
    FORMATS,
    TO_BE_CONFIRMED,
    BoardConfig,
    FieldLayout,
    FrameLayout,
    WheelConfig,
)

PACKAGE = "rover_wheel_boards"
WHEELS = ("fr", "fl", "br", "bl")  # node id order
FRAME_FIELDS = {
    "sensors": ("drive_current", "steer_current", "drive_velocity", "steer_angle"),
    "motors": ("drive", "steer", "sequence"),
    "heartbeat": ("first", "second"),
    "heartbeat_reply": (
        "sum",
        "state",
        "protocol_version",
        "config_hash",
        "last_sequence",
        "overflows",
    ),
    "limit": ("left", "right"),
}
STATE_BITS = (
    "restarted",
    "limit_left",
    "limit_right",
    "steer_cut",
    "filter_fault",
    "motors_timed_out",
)
SECONDS = (
    "board_period",
    "motor_timeout",
    "restarted_hold",
    "reply_deadline",
    "watchdog_timeout",
)


class ConfigError(ValueError):
    """A value is missing or wrong; the message names the key and the file.

    Example:
        >>> str(ConfigError("fr.yaml: board.fr.chip is missing"))
        'fr.yaml: board.fr.chip is missing'
    """


class ParameterFile:
    """The values under /**: ros__parameters of one file, looked up by dotted key.

    Example:
        >>> common = ParameterFile("config/common.yaml")  # doctest: +SKIP
        >>> common.value("sensors.type", int)  # doctest: +SKIP
        4
    """

    def __init__(self, path):
        self._path = Path(path)
        try:
            content = yaml.safe_load(self._path.read_text(encoding="utf-8"))
            self._values = content["/**"]["ros__parameters"]
        except (OSError, yaml.YAMLError, KeyError, TypeError) as error:
            raise ConfigError(f"{path}: cannot read /**: ros__parameters ({error})") from error
        self._unconfirmed = []

    @property
    def path(self):
        """The file read."""
        return self._path

    @property
    def unconfirmed(self):
        """Keys read so far that are still to be confirmed."""
        return tuple(self._unconfirmed)

    def value(self, key, kind):
        """The value at the dotted `key` as `kind` (an int also passes as float).

        Raises:
            ConfigError: the key is missing or its value is of another type.
        """
        found = self._find(key)
        accepted = (int, float) if kind is float else kind
        if not isinstance(found, accepted) or (isinstance(found, bool) and kind is not bool):
            raise ConfigError(f"{self._path}: {key} must be {kind.__name__}, got {found!r}")
        return float(found) if kind is float else found

    def hardware(self, key, kind):
        """As value, but None for a value marked to_be_confirmed, which is then recorded."""
        if self._find(key) == TO_BE_CONFIRMED:
            self._unconfirmed.append(key)
            return None
        return self.value(key, kind)

    def _find(self, key):
        found = self._values
        for part in key.split("."):
            if not isinstance(found, dict) or part not in found:
                raise ConfigError(f"{self._path}: {key} is missing")
            found = found[part]
        return found


class ConfigLoader:
    """Loads the whole configuration.

    Args:
        config_dir: folder holding common.yaml and boards/; default: the installed share.
        share_of: package name to its share folder, for gear_ratio_key; default: the ament index.

    Example:
        >>> config = ConfigLoader().load()  # doctest: +SKIP
        >>> config.can_id("fl", "sensors")  # doctest: +SKIP
        68
    """

    def __init__(self, config_dir=None, share_of=None):
        if share_of is None:
            from ament_index_python.packages import get_package_share_directory

            share_of = get_package_share_directory
        self._share_of = share_of
        self._dir = Path(config_dir) if config_dir else Path(share_of(PACKAGE)) / "config"

    def files(self, wheel):
        """The parameter files of one board, in load order."""
        return (self._dir / "common.yaml", self._dir / "boards" / f"{wheel}.yaml")

    def load(self):
        """The WheelConfig; ConfigError on a missing or wrong value."""
        common = ParameterFile(self._dir / "common.yaml")
        counts = common.hardware("drive_counts_per_motor_rev", float)
        if counts is not None and counts <= 0.0:
            raise ConfigError(f"{common.path}: drive_counts_per_motor_rev must be above zero")
        unconfirmed = [("", key, str(common.path)) for key in common.unconfirmed]
        boards = []
        for wheel in WHEELS:
            file = ParameterFile(self.files(wheel)[1])
            boards.append(self._board(file, wheel))
            unconfirmed += [(wheel, key, str(file.path)) for key in file.unconfirmed]
        if len({b.node_id for b in boards}) != len(boards):
            raise ConfigError(f"{self._dir}: node_id values must differ")
        return WheelConfig(
            **self._timing(common),
            frames=tuple(self._frame(common, n, f) for n, f in FRAME_FIELDS.items()),
            motors_kind=common.value("motors.kind", str),
            motors_safe=tuple(common.value("motors.safe", list)),
            motors_period=common.value("motors.period", float),
            motors_raw_max=common.value("motors.raw_max", int),
            heartbeat_kind=common.value("heartbeat.kind", str),
            heartbeat_period=common.value("heartbeat.period", float),
            heartbeat_value_max=common.value("heartbeat.value_max", int),
            state_bits=tuple((n, common.value(f"state_bits.{n}", int)) for n in STATE_BITS),
            drive_counts_per_motor_rev=counts,
            gear_ratio=self._referenced(common),
            boards=tuple(boards),
            unconfirmed=tuple(unconfirmed),
        )

    @staticmethod
    def _timing(common):
        values = {k: common.value(k, int) for k in ("protocol_version", "id_shift", "bitrate")}
        values.update({k: common.value(k, float) for k in SECONDS})
        values["can_timing"] = tuple(
            (int(name.removeprefix("hz_")), tuple(common.value(f"mcp2515.{name}", list)))
            for name in common.value("mcp2515", dict)
        )
        return values

    @staticmethod
    def _frame(common, name, field_names):
        length = common.value(f"{name}.length", int)
        fields = []
        for field in field_names:
            key = f"{name}.{field}"
            invalid = None
            if "invalid" in common.value(key, dict):
                invalid = common.value(f"{key}.invalid", int)
            layout = FieldLayout(
                field,
                common.value(f"{key}.offset", int),
                common.value(f"{key}.type", str),
                common.value(f"{key}.scale", float),
                invalid,
            )
            if layout.type not in FORMATS or not 0 <= layout.offset <= length - layout.size:
                raise ConfigError(f"{common.path}: {key} has a bad type or leaves the frame")
            fields.append(layout)
        return FrameLayout(name, common.value(f"{name}.type", int), length, tuple(fields))

    def _referenced(self, common):
        reference = common.value("gear_ratio_key", str)
        try:
            package, file, key = reference.split("/")
            path = Path(self._share_of(package)) / "config" / file
            value = yaml.safe_load(path.read_text(encoding="utf-8"))
            for part in key.split("."):
                value = value[part]
            return float(value)
        except (ValueError, KeyError, TypeError, OSError, LookupError) as error:
            raise ConfigError(f"{common.path}: gear_ratio_key {reference}: {error}") from error

    @staticmethod
    def _board(file, wheel):
        def read(key, kind):
            return file.hardware(f"board.{wheel}.{key}", kind)

        return BoardConfig(
            wheel=wheel,
            node_id=file.value(f"node_id.{wheel}", int),
            chip=read("chip", str),
            crystal_hz=read("crystal_hz", int),
            invert_drive_motor=read("invert.drive_motor", bool),
            invert_steer_motor=read("invert.steer_motor", bool),
            invert_drive_encoder=read("invert.drive_encoder", bool),
            invert_steer_sensor=read("invert.steer_sensor", bool),
            steer_zero=read("steer_zero", float),
            drive_current_offset=read("current.drive_offset", float),
            drive_current_scale=read("current.drive_scale", float),
            steer_current_offset=read("current.steer_offset", float),
            steer_current_scale=read("current.steer_scale", float),
            limit_swap=read("limit.swap", bool),
            limit_normally_closed=read("limit.normally_closed", bool),
        )
