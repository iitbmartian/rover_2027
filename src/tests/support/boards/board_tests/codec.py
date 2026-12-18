"""Message layouts from the ROS YAML, and the ROS codec of rover_can_bus called from Python."""

import ctypes
from dataclasses import dataclass
from pathlib import Path

import yaml

from board_tests.compiler import HERE, shared_library

REPO = Path(__file__).resolve().parents[5]
CODEC = REPO / "src" / "hardware" / "can_bus" / "rover_can_bus"
# in the order of rover_can_bus::codec::Type: name -> (bytes, signed)
TYPES = {
    "uint8": (1, False),
    "int8": (1, True),
    "uint16": (2, False),
    "int16": (2, True),
    "uint32": (4, False),
    "int32": (4, True),
    "float32": (4, True),
}


@dataclass(frozen=True)
class Field:
    name: str
    offset: int
    type: str
    scale: float = 1.0
    mask: int = 0xFFFFFFFF
    full: int = 0  # raw value of a duty of 1: the board refuses a raw value beyond it

    def edges(self):
        """The smallest, largest and near zero values the field can hold."""
        if self.type == "float32":
            return [-1e30, -1.0, 0.0, 1.0, 1e30]
        size, signed = TYPES[self.type]
        span = 1 << (8 * size)
        low = -span // 2 if signed else 0
        shift = (self.mask & -self.mask).bit_length() - 1
        high = min(low + span - 1, self.mask >> shift)
        if self.full:
            low, high = max(low, -self.full), min(high, self.full)
        raws = {low, low + 1, -1, 0, 1, high - 1, high}
        return [raw * self.scale for raw in sorted(raws) if low <= raw <= high]


@dataclass(frozen=True)
class Layout:
    """One message as the ROS side sees it: {type, length, <field>: {offset, type, scale, mask}}."""

    name: str
    to: str  # "board" or "ros"
    type: int
    length: int
    fields: tuple

    @classmethod
    def of(cls, board, root, name):
        ref = board.messages[name]
        block = yaml.safe_load((root / ref["file"]).read_text(encoding="utf-8"))
        for part in ref["key"].split("."):
            block = block[part]
        # keys a codec does not use, such as a field's unknown marker, are left out. A frame of
        # configs/can/boards.yaml holds its fields under fields:, a ROS parameter block beside type.
        known = set(Field.__dataclass_fields__) - {"name"}
        items = block["fields"].items() if isinstance(block.get("fields"), dict) else block.items()
        legacy = cls._legacy_names(ref["key"].split("."))
        fields = [
            Field(legacy.get(n, n), **{k: x for k, x in v.items() if k in known})
            for n, v in items
            if isinstance(v, dict)
        ]
        fields.sort(key=lambda f: f.offset)
        return cls(name, ref["to"], block["type"], block["length"], tuple(fields))

    @staticmethod
    def _legacy_names(key):
        """The firmware's names of a boards.yaml frame's fields (motor2.velocity -> drive_velocity),
        empty for a block that is no class frame."""
        if len(key) < 4 or key[0] != "classes" or key[2] != "frames":
            return {}
        from rover_configs.class_frames import LEGACY_NAMES

        return LEGACY_NAMES.get(key[1], {}).get(key[3], {})


class RosCodec:
    """rover_can_bus's codec.cpp built for the PC: RosCodec().encode(layout, [1.0]) -> bytes."""

    def __init__(self):
        sources = [CODEC / "src" / "codec" / "codec.cpp", HERE / "ros_codec_bridge.cpp"]
        self._lib = ctypes.CDLL(str(shared_library("ros_codec", sources, [CODEC / "include"])))
        place = [ctypes.c_int, ctypes.c_int, ctypes.c_double, ctypes.c_uint32]
        self._lib.ros_encode.argtypes = [*place, ctypes.c_double, ctypes.c_char_p]
        value = ctypes.POINTER(ctypes.c_double)
        self._lib.ros_decode.argtypes = [*place, ctypes.c_char_p, ctypes.c_int, value]

    @staticmethod
    def _place(field):
        return field.offset, list(TYPES).index(field.type), field.scale, field.mask

    def encode(self, layout, values):
        data = ctypes.create_string_buffer(8)
        for field, value in zip(layout.fields, values, strict=True):
            if not self._lib.ros_encode(*self._place(field), value, data):
                raise ValueError(f"{layout.name}.{field.name} cannot hold {value}")
        return data.raw[: layout.length]

    def decode(self, layout, data):
        values = []
        padded = bytes(data).ljust(8, b"\0")
        for field in layout.fields:
            value = ctypes.c_double()
            place = self._place(field)
            if not self._lib.ros_decode(*place, padded, len(data), ctypes.byref(value)):
                raise ValueError(f"{layout.name}.{field.name} cannot be read from {data.hex()}")
            values.append(value.value)
        return values
