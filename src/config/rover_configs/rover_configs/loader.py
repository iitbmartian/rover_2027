"""Read configs/can and configs/boards into a RoverConfig.

A missing value, a key given twice, an unknown class or bus, or a missing board file stops the load
with the file and the key. Values marked to_be_confirmed load as None and are listed in
RoverConfig.unconfirmed.
"""

from pathlib import Path
from types import MappingProxyType

import yaml

from rover_configs.model import Board, Bus, CanClass, FieldLayout, FrameLayout, Node, RoverConfig

PACKAGE = "rover_configs"
TO_BE_CONFIRMED = "to_be_confirmed"
MISSING = object()
# the YAML of this checkout: src/config/rover_configs/rover_configs/loader.py -> <repo>/configs
SOURCE_ROOT = Path(__file__).resolve().parents[4] / "configs"


class ConfigError(ValueError):
    """A value is missing, given twice or wrong; the message names the file and the key.

    Example:
        >>> str(ConfigError("can/nodes.yaml: fr is given twice"))
        'can/nodes.yaml: fr is given twice'
    """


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
        >>> nodes = Section("can/nodes.yaml", {"fr": {"node_id": 1}})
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
        """The RoverConfig; ConfigError on a missing, repeated or wrong value."""
        self._unconfirmed = []
        buses_file = self._read("can/buses.yaml")
        classes = self._classes()
        buses = self._buses(buses_file)
        nodes = self._nodes(self._read("can/nodes.yaml"), {b.name for b in buses}, classes)
        timing = buses_file.section("mcp2515_timing")
        return RoverConfig(
            id_shift=buses_file.value("id_shift", int),
            buses=buses,
            nodes=nodes,
            classes=tuple(classes.values()),
            boards=tuple(self._board(n.name) for n in nodes),
            mcp2515_timing=tuple(
                (int(k.removeprefix("hz_")), tuple(timing.value(k, list))) for k in timing
            ),
            unconfirmed=tuple(self._unconfirmed),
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
    def _nodes(file, bus_names, classes):
        nodes = file.section("nodes")
        found = []
        for name in nodes:
            node = nodes.section(name)
            bus, class_name = node.value("bus", str), node.value("class", str)
            if bus not in bus_names:
                raise ConfigError(
                    f"can/nodes.yaml: nodes.{name}.bus {bus} is not in can/buses.yaml"
                )
            if class_name not in classes:
                raise ConfigError(
                    f"can/nodes.yaml: nodes.{name}.class {class_name} has no classes/ file"
                )
            found.append(
                Node(
                    name=name,
                    node_id=node.value("node_id", int),
                    bus=bus,
                    class_name=class_name,
                    chip=node.hardware("chip", str),
                    crystal_hz=node.hardware("crystal_hz", int),
                    tx_depth=node.value("tx_depth", int, None),
                )
            )
        return tuple(found)

    def _classes(self):
        classes = {}
        for path in sorted((self._root / "can" / "classes").glob("*.yaml")):
            file = self._read(f"can/classes/{path.name}")
            name = file.value("class", str)
            if name != path.stem:
                raise ConfigError(f"can/classes/{path.name}: class must be {path.stem}, got {name}")
            frames = file.section("frames")
            settings = file.value("settings", dict, {})
            self._record_unconfirmed(f"can/classes/{path.name}", settings, "settings")
            classes[name] = CanClass(
                name=name,
                frames=tuple(self._frame(frames.section(f), f) for f in frames),
                heartbeat=file.value("heartbeat", str, None),
                heartbeat_request=file.value("heartbeat_request", str, None),
                heartbeat_while=file.value("heartbeat_while", str, None),
                settings=_frozen(file.value("settings", dict, {})),
            )
        return classes

    def _frame(self, frame, name):
        fields = frame.section("fields")
        safe = frame.value("safe", list, None)
        return FrameLayout(
            name=name,
            direction=frame.value("direction", str),
            type=frame.value("type", int),
            length=frame.value("length", int),
            fields=tuple(self._field(fields.section(f), f) for f in fields),
            kind=frame.value("kind", str, None),
            safe=None if safe is None else tuple(safe),
            at_start=frame.value("at_start", bool, None),
            cancels=tuple(frame.value("cancels", list, [])),
            period=frame.value("period", float, None),
            timeout=frame.value("timeout", float, None),
        )

    @staticmethod
    def _field(field, name):
        return FieldLayout(
            name=name,
            offset=field.value("offset", int),
            type=field.value("type", str),
            scale=field.value("scale", float),
            unit=field.value("unit", str),
            invalid=field.value("invalid", int, None),
            mask=field.value("mask", int, None),
        )

    def _board(self, name):
        relative = f"boards/{name}.yaml"
        file = self._read(relative)
        if file.value("board", str) != name:
            raise ConfigError(f"{relative}: board must be {name}")
        values = {k: v for k, v in file.mapping.items() if k != "board"}
        self._record_unconfirmed(relative, values, "")
        return Board(name=name, values=_frozen(values))

    def _record_unconfirmed(self, file, values, prefix):
        for key, value in values.items():
            full = f"{prefix}.{key}" if prefix else key
            if isinstance(value, dict):
                self._record_unconfirmed(file, value, full)
            elif value == TO_BE_CONFIRMED:
                self._unconfirmed.append((file, full))
