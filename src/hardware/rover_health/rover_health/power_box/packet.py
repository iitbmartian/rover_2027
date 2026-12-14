"""One line of text from the power box ESP32, checked and decoded. Plain Python, no ROS.

The line is `<prefix><version>,<field>,...,<field>*<checksum>`. The checksum is the XOR of every
byte before the marker, written as two hex digits. The order, kind and scale of the fields come from
configs/health/power_box.yaml and are described in docs/hardware/power_box_packet.md.
"""

import math
import re
from dataclasses import dataclass
from functools import reduce
from types import MappingProxyType

KINDS = ("int", "float")
# the fields the readings are built from; a packet definition without one of them is refused
REQUIRED = (
    "sequence",
    "uptime",
    "wifi_rssi",
    "buzzer_alarm",
    "bms_age",
    "current_sensor_volts",
    "battery_volts",
    "box_temperature",
    "box_humidity",
    "pack_voltage",
    "pack_current",
    "soc",
    "remaining_capacity",
    "cycles",
    "charge_mos",
    "discharge_mos",
    "bms_temperature_max",
    "bms_temperature_min",
)
CELL_FIELD = "cell_voltage_{number}"
UINT32 = (0, 2**32 - 1)
# whole-number fields and the values the readings messages can hold; another field is not limited
RANGES = MappingProxyType(
    {
        "sequence": UINT32,
        "uptime": UINT32,
        "cycles": (-1, 2**31 - 1),  # int32, -1 not known
        "charge_mos": (-1, 1),  # 1 on, 0 off, -1 not known
        "discharge_mos": (-1, 1),
    }
)
CHECKSUM_DIGITS = re.compile(r"[0-9A-Fa-f]{2}")


class PacketError(ValueError):
    """The datagram is not a good packet. The message says why, for a log line.

    Example:
        >>> raise PacketError("expected 24 fields, got 23")
        Traceback (most recent call last):
        rover_health.power_box.packet.PacketError: expected 24 fields, got 23
    """


@dataclass(frozen=True)
class FieldSpec:
    """One field of the line: its name, whether it is a whole number, and its scale.

    Example:
        >>> FieldSpec("soc", "float", 0.01).scale
        0.01
    """

    name: str
    kind: str  # int or float
    scale: float  # the number on the wire times this; 1.0 for an int

    def __post_init__(self):
        if self.kind not in KINDS:
            raise ValueError(f"field {self.name}: kind must be int or float, got {self.kind}")
        if not (math.isfinite(self.scale) and self.scale != 0.0):
            raise ValueError(f"field {self.name}: scale must be finite and not zero")
        if self.kind == "int" and self.scale != 1.0:
            raise ValueError(f"field {self.name}: an integer field cannot be scaled")


@dataclass(frozen=True)
class PacketSettings:
    """What a packet looks like, as configs/health/power_box.yaml says it.

    Build it with `of`. A definition without a required field, or with fewer cell fields than
    `cell_count`, is refused.

    Example:
        >>> PacketSettings.of(
        ...     prefix="PB", version=1, separator=",", marker="*", names=("sequence",),
        ...     kinds=("int",), scales=(1.0,), alarm_codes=(0, 1, 2), maximum_length=80,
        ...     cell_count=0, required=("sequence",),
        ... ).fields
        (FieldSpec(name='sequence', kind='int', scale=1.0),)
    """

    prefix: str  # text before the version number
    version: int
    separator: str  # one character between fields
    marker: str  # one character before the checksum
    fields: tuple  # of FieldSpec, in the order on the wire
    alarm_codes: tuple  # the values buzzer_alarm may have
    maximum_length: int  # bytes, a longer datagram is refused
    cell_count: int  # cell_voltage_1 to cell_voltage_<cell_count> must be fields
    required: tuple = REQUIRED

    def __post_init__(self):
        if not (self.prefix and self.version >= 0 and self.maximum_length > 0):
            raise ValueError("prefix, version and maximum_length are not usable")
        if len(self.separator) != 1 or len(self.marker) != 1 or self.separator == self.marker:
            raise ValueError("separator and marker must be two different single characters")
        if self.cell_count < 0 or not self.alarm_codes:
            raise ValueError("cell_count must not be negative and alarm_codes must not be empty")
        names = {spec.name for spec in self.fields}
        cells = [CELL_FIELD.format(number=n) for n in range(1, self.cell_count + 1)]
        missing = [name for name in (*self.required, *cells) if name not in names]
        if missing:
            raise ValueError(f"the packet definition lacks the fields {', '.join(missing)}")

    @classmethod
    def of(cls, prefix, version, separator, marker, names, kinds, scales, **others):
        """Settings from the parallel lists that the parameter file holds.

        others: alarm_codes, maximum_length, cell_count and optionally required.
        """
        if not len(names) == len(kinds) == len(scales):
            raise ValueError("names, kinds and scales must have the same length")
        fields = tuple(
            FieldSpec(name, kind, float(scale))
            for name, kind, scale in zip(names, kinds, scales, strict=True)
        )
        return cls(prefix, int(version), separator, marker, fields, **others)


@dataclass(frozen=True)
class PowerBoxPacket:
    """The numbers of one good packet, by field name, already scaled.

    Returned by `PacketDecoder.decode`; see its example.
    """

    version: int
    values: object  # read-only mapping of field name to int or float
    cell_voltages: tuple  # V, cell 1 first

    def __getitem__(self, name):
        return self.values[name]


class PacketDecoder:
    """Turns one UDP datagram into a PowerBoxPacket, or refuses it with a PacketError.

    A datagram is refused for a length over the limit, bytes that are not text, a missing or wrong
    checksum, another prefix or version, a wrong field count, a field that is not a number, an
    infinite number, a whole-number field written as NaN or outside its range in RANGES, and a
    buzzer state that is not listed.
    A float field may be NaN: the ESP32 sends it for a value it does not have.

    Example:
        >>> settings = PacketSettings.of(
        ...     prefix="PB", version=1, separator=",", marker="*",
        ...     names=("sequence", "buzzer_alarm"), kinds=("int", "int"), scales=(1.0, 1.0),
        ...     alarm_codes=(0, 1, 2), maximum_length=80, cell_count=0,
        ...     required=("sequence", "buzzer_alarm"),
        ... )
        >>> packet = PacketDecoder(settings).decode(b"PB1,7,2*26")
        >>> packet["sequence"], packet["buzzer_alarm"]
        (7, 2)
    """

    def __init__(self, settings):
        self._settings = settings

    def decode(self, datagram):
        """The PowerBoxPacket in `datagram`, bytes. Raises PacketError with the reason."""
        s = self._settings
        if len(datagram) > s.maximum_length:
            raise PacketError(f"datagram is {len(datagram)} bytes, the limit is {s.maximum_length}")
        try:
            text = datagram.decode("ascii").strip()
        except UnicodeDecodeError:
            raise PacketError("datagram is not text") from None
        body = self._without_checksum(text)
        tokens = body.split(s.separator)
        self._check_head(tokens[0])
        if len(tokens) - 1 != len(s.fields):
            raise PacketError(f"expected {len(s.fields)} fields, got {len(tokens) - 1}")
        values = {
            spec.name: self._number(spec, token)
            for spec, token in zip(s.fields, tokens[1:], strict=True)
        }
        self._check_alarm(values)
        cells = tuple(values[CELL_FIELD.format(number=n)] for n in range(1, s.cell_count + 1))
        return PowerBoxPacket(s.version, MappingProxyType(values), cells)

    def _without_checksum(self, text):
        """The text before the marker, once the checksum after it agrees with it."""
        marker = self._settings.marker
        body, found, tail = text.rpartition(marker)
        if not found:
            raise PacketError(f"no checksum: the line has no '{marker}'")
        if not CHECKSUM_DIGITS.fullmatch(tail):
            raise PacketError(f"checksum must be two hex digits, got '{tail}'")
        computed = reduce(lambda total, byte: total ^ byte, body.encode("ascii"), 0)
        if int(tail, 16) != computed:
            raise PacketError(
                f"bad checksum: the line says {tail.upper()}, the data gives {computed:02X}"
            )
        return body

    def _check_head(self, head):
        s = self._settings
        if head == f"{s.prefix}{s.version}":
            return
        number = head[len(s.prefix) :]
        if head.startswith(s.prefix) and number.isdigit():
            raise PacketError(f"version {number} is not supported, this reads version {s.version}")
        raise PacketError(
            f"not a power box packet: the line starts with '{head[:12]}', not '{s.prefix}'"
        )

    @staticmethod
    def _number(spec, token):
        token = token.strip()
        if spec.kind == "int":
            try:
                value = int(token)
            except ValueError:
                raise PacketError(f"field {spec.name}: '{token}' is not a whole number") from None
            low, high = RANGES.get(spec.name, (value, value))
            if not low <= value <= high:
                raise PacketError(f"field {spec.name}: {value} is outside {low} to {high}")
            return value
        try:
            value = float(token)
        except ValueError:
            raise PacketError(f"field {spec.name}: '{token}' is not a number") from None
        if math.isinf(value):
            raise PacketError(f"field {spec.name}: '{token}' is not finite")
        return value * spec.scale

    def _check_alarm(self, values):
        codes = self._settings.alarm_codes
        if "buzzer_alarm" in values and values["buzzer_alarm"] not in codes:
            raise PacketError(f"buzzer_alarm {values['buzzer_alarm']} is not one of {list(codes)}")
