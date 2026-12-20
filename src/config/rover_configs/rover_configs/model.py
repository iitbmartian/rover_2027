"""Frozen data of the configuration: buses, nodes, classes with their frames, and boards."""

import dataclasses
import struct
from dataclasses import dataclass
from types import MappingProxyType

FORMATS = {
    "uint8": "<B",
    "int8": "<b",
    "uint16": "<H",
    "int16": "<h",
    "uint32": "<I",
    "int32": "<i",
    "float32": "<f",
}
KINDS = ("command", "event", "stop")
FRAME_BYTES = 8  # most data bytes of a classic CAN frame


@dataclass(frozen=True)
class FieldLayout:
    """One value inside a frame: value = raw * scale, little endian.

    Example:
        >>> field = FieldLayout("steer_angle", 6, "int16", 0.0001, "rad", invalid=-32768)
        >>> data = bytearray(8)
        >>> field.write(data, 0.5)
        >>> data[6:].hex()
        '8813'
        >>> field.read(data)
        0.5
    """

    name: str
    offset: int  # first byte
    type: str  # a key of FORMATS
    scale: float
    unit: str
    invalid: int | None = None  # raw that means unknown
    mask: int | None = None  # bits of the raw value that count

    @property
    def size(self):
        """Bytes the field takes."""
        return struct.calcsize(FORMATS[self.type])

    @property
    def raw_range(self):
        """(lowest, highest) raw value of an integer type, None for float32."""
        if self.type == "float32":
            return None
        bits = 8 * self.size
        if self.type.startswith("u"):
            return 0, (1 << bits) - 1
        return -(1 << (bits - 1)), (1 << (bits - 1)) - 1

    @property
    def shift(self):
        """Bits a masked value sits above bit 0 of the raw value: the mask's lowest set bit."""
        return 0 if not self.mask else (self.mask & -self.mask).bit_length() - 1

    def write(self, data, value):
        """Put `value` into `data`; None writes the marker. ValueError if it does not fit.

        A masked field changes only the bits of its mask and keeps the others of its bytes.
        """
        if value is None and self.invalid is None:
            raise ValueError(f"{self.name} has no marker for an unknown value")
        raw = self.invalid if value is None else value / self.scale
        if self.type != "float32":
            raw = round(raw)
        if self.mask is not None:
            self._write_masked(data, raw)
            return
        try:
            struct.pack_into(FORMATS[self.type], data, self.offset, raw)
        except struct.error as error:
            raise ValueError(f"{self.name}: {value} does not fit {self.type}") from error

    def _write_masked(self, data, counted):
        """OR the counted value, shifted up into the mask, over the bits of the mask in `data`."""
        if not 0 <= counted <= self.mask >> self.shift:
            raise ValueError(f"{self.name}: {counted} does not fit the mask {self.mask:#x}")
        unsigned = "<" + FORMATS[self.type][1].upper()
        whole = struct.unpack_from(unsigned, data, self.offset)[0]
        whole = (whole & ~self.mask) | (counted << self.shift)
        struct.pack_into(unsigned, data, self.offset, whole)

    def read(self, data):
        """The value in `data`, or None for the unknown marker.

        A masked field counts only the bits of its mask, shifted down to bit 0; the marker is
        compared with that count.
        """
        raw = struct.unpack_from(FORMATS[self.type], data, self.offset)[0]
        if self.mask is not None:
            raw = (raw & self.mask) >> self.shift
        if raw == self.invalid:
            return None
        return raw * self.scale


@dataclass(frozen=True)
class FrameLayout:
    """One CAN message of a class: from the board (rx) or to it (tx).

    Example:
        >>> limit = FrameLayout("limit", "rx", type=10, length=2, fields=(
        ...     FieldLayout("left", 0, "uint8", 1.0, "pressed"),
        ...     FieldLayout("right", 1, "uint8", 1.0, "pressed")))
        >>> limit.encode(left=1, right=0).hex()
        '0100'
        >>> limit.decode(bytes([0, 1]))
        {'left': 0.0, 'right': 1.0}
    """

    name: str
    direction: str  # rx: from the board, tx: to it
    type: int  # in the bus id
    length: int  # bytes
    fields: tuple  # of FieldLayout
    kind: str | None = None  # tx only: a key of KINDS
    safe: tuple | None = None  # tx only: bytes can_bus sends when commands stop
    at_start: bool | None = None  # tx only: false sends the safe bytes only after use
    cancels: tuple = ()  # tx only: frames whose safe bytes this one stops
    period: float | None = None  # s between frames
    timeout: float | None = None  # s

    def field(self, name):
        """The FieldLayout of that name; KeyError if there is none."""
        return {f.name: f for f in self.fields}[name]

    def encode(self, **values):
        """The data bytes holding one value per field; ValueError on other names or a misfit."""
        if set(values) != {f.name for f in self.fields}:
            raise ValueError(f"{self.name} takes {[f.name for f in self.fields]}")
        data = bytearray(self.length)
        for field in self.fields:
            field.write(data, values[field.name])
        return bytes(data)

    def decode(self, data):
        """{field: value} of the data bytes; ValueError for another length."""
        if len(data) != self.length:
            raise ValueError(f"{self.name} has {self.length} bytes, got {len(data)}")
        return {f.name: f.read(data) for f in self.fields}


@dataclass(frozen=True)
class CanClass:
    """The frames every board of one class exchanges, from classes.<name> of can/boards.yaml."""

    name: str
    frames: tuple  # of FrameLayout, in file order
    heartbeat: str | None  # rx frame that shows the board lives
    heartbeat_request: str | None  # tx frame the board answers with the sum of its bytes
    settings: MappingProxyType  # class values for firmware and nodes
    heartbeat_while: str | None = None  # rx frame the board streams: it is asked only while heard

    def frame(self, name):
        """The FrameLayout of that name; KeyError if there is none."""
        return {f.name: f for f in self.frames}[name]

    def frames_to(self, direction):
        """The frames of one direction, rx or tx, in file order."""
        return tuple(f for f in self.frames if f.direction == direction)


@dataclass(frozen=True)
class Bus:
    """One CAN bus of the Raspberry Pi 5, from can/buses.yaml."""

    name: str
    role: str
    driver: str  # ROS node name of the bus's can_bus
    manager: str  # ROS node name of the bus's can_manager
    interface: str
    bitrate: int  # bit/s
    restart_ms: int
    txqueuelen: int
    controller: str
    crystal_hz: int | None  # None: to be confirmed


@dataclass(frozen=True)
class Node:
    """One board on a bus, from can/boards.yaml."""

    name: str
    node_id: int
    bus: str
    class_name: str
    chip: str | None  # None: to be confirmed
    crystal_hz: int | None  # None: to be confirmed
    tx_depth: int | None = None  # history of can/<name>/tx; None: the driver's tx_depth


@dataclass(frozen=True)
class BoardSpec:
    """One board of can/boards.yaml with its three layers merged: defaults, class and board."""

    name: str
    class_name: str
    messages: str  # stm32, stm32_servo or odrive: the message pair of the board's node
    layers: MappingProxyType  # the merged values, {board} and {bus} filled in


@dataclass(frozen=True)
class RoverConfig:
    """Everything in configs/. Produced by ConfigLoader.load; see the package example."""

    id_shift: int  # bus id = node_id << id_shift | type
    buses: tuple  # of Bus
    nodes: tuple  # of Node, in file order
    classes: tuple  # of CanClass
    mcp2515_timing: tuple  # of (crystal_hz, (cnf1, cnf2, cnf3))
    unconfirmed: tuple  # of (file, dotted key)
    specs: tuple = ()  # of BoardSpec, in file order
    # defaults.topics of boards.yaml: rx, tx, health, ...
    topics: MappingProxyType = dataclasses.field(default_factory=lambda: MappingProxyType({}))
    # {(board, motor1 or motor2): CurrentSensor} of can/current_sensors.yaml
    current_sensors: MappingProxyType = dataclasses.field(
        default_factory=lambda: MappingProxyType({})
    )

    def bus(self, name):
        """The Bus of that name; KeyError if there is none."""
        return {b.name: b for b in self.buses}[name]

    def node(self, name):
        """The Node of that name; KeyError if there is none."""
        return {n.name: n for n in self.nodes}[name]

    def current_sensor(self, board, motor):
        """The CurrentSensor of a motor, None for one without a sensor."""
        return self.current_sensors.get((board, motor))

    def topic(self, board, key):
        """The topic `key` (rx, tx, health, ...) of a board: the pattern of boards.yaml with the
        board's name."""
        return self.topics[key].replace("{board}", board)

    def topic_pattern(self, key):
        """The topic `key` as the drivers and the supervisor take it, {device} for the board."""
        return self.topics[key].replace("{board}", "{device}")

    def nodes_on(self, bus):
        """The nodes of one bus, in file order."""
        return tuple(n for n in self.nodes if n.bus == bus)

    def nodes_of(self, class_name):
        """The nodes of one class, in file order."""
        return tuple(n for n in self.nodes if n.class_name == class_name)

    def can_class(self, name):
        """The CanClass of that name; KeyError if there is none."""
        return {c.name: c for c in self.classes}[name]

    def frame(self, node, frame):
        """The FrameLayout `frame` of a node's class."""
        return self.can_class(self.node(node).class_name).frame(frame)

    def can_id(self, node, frame):
        """The bus id of a frame of a node."""
        return self.node(node).node_id << self.id_shift | self.frame(node, frame).type
