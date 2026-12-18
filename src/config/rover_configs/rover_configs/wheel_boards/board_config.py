"""The wheel boards' configuration as frozen data, and how a frame's bytes are read and written.

Used by launch files, the header writer and anyone who packs or unpacks a wheel frame. Values are in
the units of config/common.yaml. None stands for a value that is unknown or still to be confirmed.
"""

import struct
from dataclasses import dataclass

TO_BE_CONFIRMED = "to_be_confirmed"
FORMATS = {"uint8": "<B", "int8": "<b", "int16": "<h", "uint16": "<H"}


@dataclass(frozen=True)
class FieldLayout:
    """One value inside a frame: value = raw * scale, little endian.

    Example:
        >>> field = FieldLayout("steer_angle", offset=6, type="int16", scale=0.0001, invalid=-32768)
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
    invalid: int | None = None  # raw that means unknown
    mask: int | None = None  # bits of the raw value that count, shifted down; a shared byte

    @property
    def size(self):
        """Bytes the field takes."""
        return struct.calcsize(FORMATS[self.type])

    @property
    def shift(self):
        """Bits a masked value sits above bit 0: the lowest set bit of the mask."""
        return 0 if not self.mask else (self.mask & -self.mask).bit_length() - 1

    def write(self, data, value):
        """Put `value` into `data`; None writes the unknown marker.

        Raises:
            ValueError: None without a marker, or a value outside the field's range.
        """
        if value is None and self.invalid is None:
            raise ValueError(f"{self.name} has no marker for an unknown value")
        raw = self.invalid if value is None else round(value / self.scale)
        try:
            if self.mask is not None:
                raw = self._masked(data, raw)
            struct.pack_into(FORMATS[self.type], data, self.offset, raw)
        except struct.error as error:
            raise ValueError(f"{self.name}: {value} does not fit {self.type}") from error

    def _masked(self, data, counted):
        """The raw bytes with `counted` OR-ed into the bits of the mask and the other bits kept."""
        if not 0 <= counted <= self.mask >> self.shift:
            raise ValueError(f"{self.name}: {counted} does not fit the mask {self.mask:#x}")
        whole = struct.unpack_from(FORMATS[self.type], data, self.offset)[0]
        return (whole & ~self.mask) | (counted << self.shift)

    def read(self, data):
        """The value in `data`, or None for the unknown marker."""
        raw = struct.unpack_from(FORMATS[self.type], data, self.offset)[0]
        if self.mask is not None:
            raw = (raw & self.mask) >> self.shift
        return None if raw == self.invalid else raw * self.scale


@dataclass(frozen=True)
class FrameLayout:
    """One CAN message: its type, length and fields.

    Example:
        >>> limit = FrameLayout("limit", type=10, length=2, fields=(
        ...     FieldLayout("left", 0, "uint8", 1.0), FieldLayout("right", 1, "uint8", 1.0)))
        >>> limit.encode(left=1, right=0).hex()
        '0100'
        >>> limit.decode(bytes([0, 1]))
        {'left': 0.0, 'right': 1.0}
    """

    name: str
    type: int
    length: int  # bytes
    fields: tuple  # of FieldLayout

    def encode(self, **values):
        """The data bytes holding one value per field.

        Raises:
            ValueError: the names differ from the fields, or a value does not fit.
        """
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
class BoardConfig:
    """What belongs to one board. Produced by ConfigLoader.load; see its example."""

    wheel: str  # fr, fl, br or bl
    node_id: int
    chip: str | None
    crystal_hz: int | None
    invert_drive_motor: bool | None
    invert_steer_motor: bool | None
    invert_drive_encoder: bool | None
    invert_steer_sensor: bool | None
    steer_zero: float | None  # rad
    drive_current_offset: float | None  # raw ADC counts
    drive_current_scale: float | None  # A per count
    steer_current_offset: float | None  # raw ADC counts
    steer_current_scale: float | None  # A per count
    limit_swap: bool | None
    limit_normally_closed: bool | None


@dataclass(frozen=True)
class WheelConfig:
    """Everything the YAML files say. Produced by ConfigLoader.load; see its example."""

    protocol_version: int
    id_shift: int
    bitrate: int  # bit/s
    board_period: float  # s
    motor_timeout: float  # s
    restarted_hold: float  # s
    reply_deadline: float  # s
    watchdog_timeout: float  # s
    can_timing: tuple  # of (crystal_hz, (cnf1, cnf2, cnf3))
    frames: tuple  # of FrameLayout
    motors_kind: str
    motors_safe: tuple  # bytes
    motors_period: float  # s
    motors_raw_max: int
    heartbeat_kind: str
    heartbeat_period: float  # s
    heartbeat_value_max: int
    state_bits: tuple  # of (name, bit)
    drive_counts_per_motor_rev: float | None
    gear_ratio: float  # motor turns per wheel turn
    boards: tuple  # of BoardConfig, in node id order
    unconfirmed: tuple  # of (wheel or "" for common, key, file)

    def frame(self, name):
        """The FrameLayout of that name; KeyError if there is none."""
        return {f.name: f for f in self.frames}[name]

    def board(self, wheel):
        """The BoardConfig of that wheel; KeyError if there is none."""
        return {b.wheel: b for b in self.boards}[wheel]

    def can_id(self, wheel, frame):
        """The bus id of a frame of a wheel's board."""
        return self.board(wheel).node_id << self.id_shift | self.frame(frame).type

    def unconfirmed_for(self, wheel):
        """(key, file) of every value still to be confirmed that this board needs."""
        return tuple((key, file) for owner, key, file in self.unconfirmed if owner in ("", wheel))
