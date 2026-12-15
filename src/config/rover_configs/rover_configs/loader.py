"""Read configs/can/boards.yaml and buses.yaml, and the arm's ODrive values, into a RoverConfig.

A missing value, a key given twice or unknown, or an unknown class or bus stops the load with the
file and the key. Values marked to_be_confirmed load as None and are listed in
RoverConfig.unconfirmed.
"""

from pathlib import Path
from types import MappingProxyType

import yaml

from rover_configs.board_layers import BoardLayers
from rover_configs.class_frames import ClassFrames
from rover_configs.config_error import ConfigError
from rover_configs.model import Board, BoardSpec, Bus, CanClass, Node, RoverConfig

PACKAGE = "rover_configs"
TO_BE_CONFIRMED = "to_be_confirmed"
MISSING = object()
# the YAML of this checkout: src/config/rover_configs/rover_configs/loader.py -> <repo>/configs
SOURCE_ROOT = Path(__file__).resolve().parents[4] / "configs"


class _UniqueKeyLoader(yaml.SafeLoader):
    """A SafeLoader that refuses a mapping key given twice."""

    def construct_mapping(self, node, deep=False):
        seen = set()
        for key_node, _ in node.value:
            key = self.construct_object(key_node, deep=deep)
            if key in seen:
                raise ConfigError(f"{key} is given twice (line {key_node.start_mark.line + 1})")
            seen.add(key)
        return super().construct_mapping(node, deep)


def _frozen(value):
    """`value` with every dict read only and every list a tuple."""
    if isinstance(value, dict):
        return MappingProxyType({k: _frozen(v) for k, v in value.items()})
    if isinstance(value, list):
        return tuple(_frozen(v) for v in value)
    return value


class Section:
    """The values of one mapping in one file, looked up by dotted key.

    Example:
        >>> nodes = Section("can/boards.yaml", {"fr": {"node_id": 1}})
        >>> nodes.value("fr.node_id", int)
        1
    """

    def __init__(self, file, values, prefix="", unconfirmed=None):
        self._file = file
        self._values = values
        self._prefix = prefix
        self._unconfirmed = [] if unconfirmed is None else unconfirmed

    @property
    def unconfirmed(self):
        """(file, dotted key) of every to_be_confirmed value read so far."""
        return self._unconfirmed

    @property
    def mapping(self):
        """The raw values of this mapping."""
        return self._values

    def __iter__(self):
        """The keys of this mapping, in file order."""
        return iter(tuple(self._values))

    def keys(self):
        """The keys of this mapping, in file order, the same as iterating it."""
        return iter(self)

    def section(self, key):
        """The mapping at the single `key` (dots belong to the name) as a Section."""
        found = self._values.get(key, MISSING)
        if found is MISSING:
            raise ConfigError(f"{self._file}: {self._full(key)} is missing")
        if not isinstance(found, dict):
            raise ConfigError(f"{self._file}: {self._full(key)} must be a mapping, got {found!r}")
        return Section(self._file, found, self._full(key), self._unconfirmed)

    def value(self, key, kind, default=MISSING):
        """The value at the dotted `key` as `kind` (an int passes as float).

        Raises:
            ConfigError: the key is missing (and has no default) or its value is of another type.
        """
        found = self._find(key)
        if found is MISSING:
            if default is MISSING:
                raise ConfigError(f"{self._file}: {self._full(key)} is missing")
            return default
        accepted = (int, float) if kind is float else kind
        if not isinstance(found, accepted) or (isinstance(found, bool) and kind is not bool):
            raise ConfigError(
                f"{self._file}: {self._full(key)} must be {kind.__name__}, got {found!r}"
            )
        return float(found) if kind is float else found

    def hardware(self, key, kind):
        """As value, but None for a to_be_confirmed value, which is then recorded."""
        if self._find(key) == TO_BE_CONFIRMED:
            self._unconfirmed.append((self._file, self._full(key)))
            return None
        return self.value(key, kind)

    def _full(self, key):
        return f"{self._prefix}.{key}" if self._prefix else key

    def _find(self, key):
        found = self._values
        for part in key.split("."):
            if not isinstance(found, dict) or part not in found:
                return MISSING
            found = found[part]
        return found


class ConfigLoader:
    """Loads configs/.

    Args:
        root: the configs folder; default: the installed share, else configs/ of this checkout.

    Example:
        >>> config = ConfigLoader().load()  # doctest: +SKIP
        >>> config.node("wrist").bus  # doctest: +SKIP
        'can1'
    """

    def __init__(self, root=None):
        self._root = Path(root) if root else self._default_root()
        self._unconfirmed = []

    @property
    def root(self):
        """The configs folder read."""
        return self._root

    def load(self):
        """The RoverConfig; ConfigError on a missing, repeated, unknown or wrong value."""
        self._unconfirmed = []
        buses_file = self._read("can/buses.yaml")
        boards_file = self._read("can/boards.yaml")
        layers = BoardLayers(boards_file.mapping)
        arm = self._read("arm/boards.yaml").section("arm_boards").section("ros__parameters")
        classes = self._classes(layers, arm)
        buses = self._buses(buses_file)
        nodes = self._nodes(boards_file.section("boards"), layers, {b.name for b in buses})
        timing = buses_file.section("mcp2515_timing")
        return RoverConfig(
            id_shift=buses_file.value("id_shift", int),
            buses=buses,
            nodes=nodes,
            classes=tuple(classes.values()),
            boards=tuple(
                self._board(boards_file.section("boards"), layers, n.name, arm) for n in nodes
            ),
            mcp2515_timing=tuple(
                (int(k.removeprefix("hz_")), tuple(timing.value(k, list))) for k in timing
            ),
            unconfirmed=tuple(self._unconfirmed),
            specs=tuple(self._spec(layers, n.name) for n in nodes),
            topics=_frozen(layers.defaults["topics"]),
        )

    @staticmethod
    def _default_root():
        try:
            from ament_index_python.packages import get_package_share_directory

            return Path(get_package_share_directory(PACKAGE))
        except (ImportError, LookupError):
            return SOURCE_ROOT

    def _read(self, relative):
        path = self._root / relative
        try:
            content = yaml.load(path.read_text(encoding="utf-8"), Loader=_UniqueKeyLoader)
        except ConfigError as error:
            raise ConfigError(f"{relative}: {error}") from error
        except (OSError, yaml.YAMLError) as error:
            raise ConfigError(f"{relative}: cannot read ({error})") from error
        if not isinstance(content, dict):
            raise ConfigError(f"{relative}: must hold a mapping")
        return Section(relative, content, unconfirmed=self._unconfirmed)

    def _buses(self, file):
        buses = file.section("buses")
        return tuple(self._bus(buses.section(name), name) for name in buses)

    @staticmethod
    def _bus(bus, name):
        return Bus(
            name=name,
            role=bus.value("role", str),
            driver=bus.value("driver", str),
            manager=bus.value("manager", str),
            interface=bus.value("interface", str),
            bitrate=bus.value("bitrate", int),
            restart_ms=bus.value("restart_ms", int),
            txqueuelen=bus.value("txqueuelen", int),
            controller=bus.value("controller", str),
            crystal_hz=bus.hardware("crystal_hz", int),
        )

    @staticmethod
    def _nodes(boards, layers, bus_names):
        found = []
        for name in boards:
            board = boards.section(name)
            bus, class_name = board.value("bus", str), board.value("class", str)
            if bus not in bus_names:
                raise ConfigError(
                    f"can/boards.yaml: boards.{name}.bus {bus} is not in can/buses.yaml"
                )
            depth = layers.board(name)["node"]["tx_depth"]
            found.append(
                Node(
                    name=name,
                    node_id=board.value("node_id", int),
                    bus=bus,
                    class_name=class_name,
                    chip=board.hardware("chip", str),
                    crystal_hz=board.hardware("crystal_hz", int),
                    # only a class or a board that sets its own history; else the driver's
                    tx_depth=None if depth == layers.defaults["node"]["tx_depth"] else depth,
                )
            )
        return tuple(found)

    def _classes(self, layers, arm):
        classes = {}
        for name in layers.classes:
            merged = Section(
                "can/boards.yaml", layers.can_class(name), f"classes.{name}", self._unconfirmed
            )
            settings = self._settings(merged, arm)
            self._record_unconfirmed("can/boards.yaml", settings, f"classes.{name}.settings")
            heartbeat = merged.mapping.get("heartbeat", {})
            classes[name] = CanClass(
                name=name,
                frames=ClassFrames(name, merged).frames(),
                heartbeat=heartbeat.get("reply"),
                heartbeat_request=heartbeat.get("request"),
                settings=_frozen(settings),
            )
        return classes

    @staticmethod
    def _settings(merged, arm):
        """The class values the firmware and the old nodes read: its settings, the protocol version,
        status bits and heartbeat count of its rules, and the ODrive numbers of the arm."""
        found = dict(merged.value("settings", dict, {}))
        ready = merged.mapping.get("ready", {})
        if "protocol" in ready:
            found["protocol_version"] = ready["protocol"]["equals"]
        if "status" in merged.mapping:
            found["state_bits"] = dict(merged.mapping["status"]["bits"])
        heartbeat = merged.mapping.get("heartbeat", {})
        if "value_max" in heartbeat:
            found["heartbeat_value_max"] = heartbeat["value_max"]
        if merged.value("messages", str) == "odrive":
            found.update(arm.value("odrive", dict))
        return found

    def _board(self, boards, layers, name, arm):
        """The Board of one name: the firmware calibration, plus what the old nodes read of the
        arm or of the frames (a PWM range, a gear ratio and a zero offset)."""
        board = boards.section(name)
        values = dict(board.value("calibration", dict, {}))
        self._record_unconfirmed("can/boards.yaml", values, f"boards.{name}.calibration")
        if board.value("class", str) in ("wrist", "base"):
            motors = layers.board(name)["frames"]["motors"]["fields"]
            values["pwm_max"] = motors["motor1.duty"]["full"]
        axes = arm.section("axes")
        if name in axes.mapping:
            axis = axes.section(name)
            values["gear_ratio"] = axis.value("gear_ratio", float)
            values["zero_offset_turns"] = axis.value("zero_offset_turns", float)
        return Board(name=name, values=_frozen(values))

    @staticmethod
    def _spec(layers, name):
        merged = layers.board(name)
        return BoardSpec(
            name=name,
            class_name=merged["class"],
            messages=merged["messages"],
            layers=_frozen(merged),
        )

    def _record_unconfirmed(self, file, values, prefix):
        for key, value in values.items():
            full = f"{prefix}.{key}" if prefix else key
            if isinstance(value, dict):
                self._record_unconfirmed(file, value, full)
            elif value == TO_BE_CONFIRMED:
                self._unconfirmed.append((file, full))
