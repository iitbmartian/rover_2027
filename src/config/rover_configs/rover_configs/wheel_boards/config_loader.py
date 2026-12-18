"""Read the wheel boards' configuration from configs/ into a WheelConfig.

The final wheel frames are class wheel of configs/can/boards.yaml; node ids, chips, crystals and
calibration are the boards.<wheel> entries of the same file. Needs rover_configs and python3-yaml,
and ament_index_python unless the caller names the folders. A missing value stops the load with the
key and file.
"""

from pathlib import Path

import yaml

from rover_configs import ConfigError as ConfigsError
from rover_configs import ConfigLoader as ConfigsLoader
from rover_configs.wheel_boards.board_config import (
    FORMATS,
    BoardConfig,
    FieldLayout,
    FrameLayout,
    WheelConfig,
)

WHEEL_CLASS = "wheel"
WHEELS = ("fr", "fl", "br", "bl")  # node id order
FRAMES = ("motor1_sensors", "motor2_sensors", "motors", "heartbeat", "heartbeat_reply")
STATE_BITS = (
    "restarted",
    "limit_left",
    "limit_right",
    "steer_cut",
    "magnet_lost",
    "motors_timed_out",
)
# seconds value -> its dotted key in the wheel class of boards.yaml, and where the loader reads it
SECONDS = {
    "board_period": "settings.board_period",
    "motor_timeout": "frames.motors.timeout",
    "restarted_hold": "settings.restarted_hold",
    "reply_deadline": "heartbeat.timeout",
    "watchdog_timeout": "settings.watchdog_timeout",
}
BOARDS_FILE = "can/boards.yaml"
CLASS_KEY = f"classes.{WHEEL_CLASS}"
# BoardConfig field -> (key in boards.<wheel>.calibration, kind)
CALIBRATION = {
    "invert_drive_motor": ("invert.drive_motor", bool),
    "invert_steer_motor": ("invert.steer_motor", bool),
    "invert_drive_encoder": ("invert.drive_encoder", bool),
    "invert_steer_sensor": ("invert.steer_sensor", bool),
    "steer_zero": ("steer_zero", float),
    "drive_current_offset": ("current.drive_offset", float),
    "drive_current_scale": ("current.drive_scale", float),
    "steer_current_offset": ("current.steer_offset", float),
    "steer_current_scale": ("current.steer_scale", float),
    "limit_swap": ("limit.swap", bool),
    "limit_normally_closed": ("limit.normally_closed", bool),
}


class ConfigError(ValueError):
    """A value is missing or wrong; the message names the key and the file.

    Example:
        >>> str(ConfigError("can/boards.yaml: boards.fr.calibration.steer_zero is missing"))
        'can/boards.yaml: boards.fr.calibration.steer_zero is missing'
    """


def _checked(value, kind, where):
    """`value` as `kind` (an int passes as float), None for to_be_confirmed; ConfigError else."""
    if value is None:
        return None
    accepted = (int, float) if kind is float else kind
    if not isinstance(value, accepted) or (isinstance(value, bool) and kind is not bool):
        raise ConfigError(f"{where} must be {kind.__name__}, got {value!r}")
    return float(value) if kind is float else value


def _dotted(values, key, where, prefix=""):
    for part in key.split("."):
        if part not in values:
            raise ConfigError(f"{where}: {prefix}{key} is missing")
        values = values[part]
    return values


def _checkout_share(root):
    """A share_of that finds a package under `root`/src/<group>/<package>."""

    def share_of(package):
        found = sorted((Path(root) / "src").glob(f"*/{package}"))
        if not found:
            raise LookupError(f"{package} is not under {root}/src")
        return str(found[0])

    return share_of


class ConfigLoader:
    """Loads the wheel boards' part of configs/.

    Args:
        config_dir: the configs folder; default: the installed share of rover_configs.
            A named folder finds other packages in the checkout beside it (src/<group>/<package>).
        share_of: package name to its share folder, for gear_ratio_key; default: the checkout beside
            a named config_dir, else the ament index.

    Example:
        >>> config = ConfigLoader().load()  # doctest: +SKIP
        >>> config.can_id("fl", "motor1_sensors")  # doctest: +SKIP
        76
    """

    def __init__(self, config_dir=None, share_of=None):
        if config_dir and share_of is None:
            share_of = _checkout_share(Path(config_dir).resolve().parent)
        elif share_of is None:
            from ament_index_python.packages import get_package_share_directory

            share_of = get_package_share_directory
        self._share_of = share_of
        self._dir = Path(config_dir) if config_dir else Path(share_of("rover_configs"))

    def load(self):
        """The WheelConfig; ConfigError on a missing or wrong value."""
        try:
            config = ConfigsLoader(self._dir).load()
            wheel = config.can_class(WHEEL_CLASS)
        except (ConfigsError, KeyError) as error:
            raise ConfigError(f"{self._dir}: {error}") from error
        settings = wheel.settings
        counts = _checked(
            self._confirmed(settings, "drive_counts_per_motor_rev"),
            float,
            f"{BOARDS_FILE}: {CLASS_KEY}.settings.drive_counts_per_motor_rev",
        )
        if counts is not None and counts <= 0.0:
            raise ConfigError(
                f"{BOARDS_FILE}: {CLASS_KEY}.settings.drive_counts_per_motor_rev must be above zero"
            )
        motors, heartbeat = wheel.frame("motors"), wheel.frame("heartbeat")
        buses = [config.bus(config.node(wheel).bus) for wheel in WHEELS]
        if len({b.bitrate for b in buses}) > 1:
            raise ConfigError("can/buses.yaml: the buses of the wheel boards differ in bitrate")
        bus = buses[0]
        return WheelConfig(
            protocol_version=self._setting(settings, "protocol_version", int),
            id_shift=config.id_shift,
            bitrate=bus.bitrate,
            **{name: self._seconds(wheel, key) for name, key in SECONDS.items()},
            can_timing=config.mcp2515_timing,
            frames=tuple(self._frame(wheel.frame(name)) for name in FRAMES),
            motors_kind=motors.kind,
            motors_safe=motors.safe,
            motors_period=motors.period,
            motors_raw_max=self._setting(settings, "motors_raw_max", int),
            heartbeat_kind=heartbeat.kind,
            heartbeat_period=heartbeat.period,
            heartbeat_value_max=self._setting(settings, "heartbeat_value_max", int),
            state_bits=tuple(
                (n, self._setting(settings, f"state_bits.{n}", int)) for n in STATE_BITS
            ),
            drive_counts_per_motor_rev=counts,
            gear_ratio=self._referenced(self._setting(settings, "gear_ratio_key", str)),
            boards=tuple(self._board(config, w) for w in WHEELS),
            unconfirmed=self._unconfirmed(config),
        )

    @staticmethod
    def _confirmed(settings, key):
        value = _dotted(settings, key, BOARDS_FILE, f"{CLASS_KEY}.settings.")
        return None if value == "to_be_confirmed" else value

    @staticmethod
    def _setting(settings, key, kind):
        where = f"{BOARDS_FILE}: {CLASS_KEY}.settings.{key}"
        return _checked(_dotted(settings, key, BOARDS_FILE, f"{CLASS_KEY}.settings."), kind, where)

    @staticmethod
    def _seconds(wheel, key):
        head, *rest = key.split(".")
        if head == "settings":
            return ConfigLoader._setting(wheel.settings, rest[0], float)
        name, attribute = (wheel.heartbeat, "timeout") if head == "heartbeat" else rest
        value = getattr(wheel.frame(name), attribute)
        if value is None:
            raise ConfigError(f"{BOARDS_FILE}: {CLASS_KEY}.{key} is missing")
        return float(value)

    @staticmethod
    def _frame(frame):
        fields = []
        for field in frame.fields:
            layout = FieldLayout(
                field.name, field.offset, field.type, field.scale, field.invalid, field.mask
            )
            if layout.type not in FORMATS or not 0 <= layout.offset <= frame.length - layout.size:
                key = f"{CLASS_KEY}.frames.{frame.name}.fields.{field.name}"
                raise ConfigError(f"{BOARDS_FILE}: {key} has a bad type or leaves the frame")
            fields.append(layout)
        return FrameLayout(frame.name, frame.type, frame.length, tuple(fields))

    def _referenced(self, reference):
        try:
            package, file, key = reference.split("/")
            path = Path(self._share_of(package)) / "config" / file
            value = yaml.safe_load(path.read_text(encoding="utf-8"))
            for part in key.split("."):
                value = value[part]
            return float(value)
        except (ValueError, KeyError, TypeError, OSError, LookupError) as error:
            raise ConfigError(
                f"{BOARDS_FILE}: settings.gear_ratio_key {reference}: {error}"
            ) from error

    @staticmethod
    def _board(config, wheel):
        try:
            node, values = config.node(wheel), config.board(wheel).values
        except KeyError as error:
            raise ConfigError(f"{BOARDS_FILE}: wheel board {wheel} is missing") from error
        prefix = f"boards.{wheel}.calibration."
        calibration = {}
        for name, (key, kind) in CALIBRATION.items():
            value = _dotted(values, key, BOARDS_FILE, prefix)
            value = None if value == "to_be_confirmed" else value
            calibration[name] = _checked(value, kind, f"{BOARDS_FILE}: {prefix}{key}")
        return BoardConfig(
            wheel=wheel,
            node_id=_checked(node.node_id, int, f"{BOARDS_FILE}: boards.{wheel}.node_id"),
            chip=node.chip,
            crystal_hz=node.crystal_hz,
            **calibration,
        )

    @staticmethod
    def _unconfirmed(config):
        """(wheel or "" for the class, key, file) of every value a wheel board still needs."""
        found = []
        for file, key in config.unconfirmed:
            head, owner, *_ = key.split(".")
            if head == "classes" and owner == WHEEL_CLASS:
                found.append(("", key, file))
            elif head == "boards" and owner in WHEELS:
                found.append((owner, key, file))
        return tuple(found)
