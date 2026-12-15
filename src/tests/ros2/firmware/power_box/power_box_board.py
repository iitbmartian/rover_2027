"""What the power box tests share: the board on the PC with its own clock, and the BMS frames.

HostBoard reads the real clock; these tests need the board to see 1 s pass in no time, so the box
calls the library of HostBoard with its own milliseconds.
"""

import ctypes
import struct
from functools import cache

import yaml
from board_tests.codec import REPO
from board_tests.host import MOST, HostBoard
from board_tests.manifest import Catalogue
from rover_health.power_box.packet import PacketDecoder, PacketSettings

CATALOGUE = Catalogue.of_repository(REPO)
BMS_ID, READINGS_ID = 0, 1  # board_receive
LINE_ID, REQUEST_ID = 0, 1  # board_take
LAYOUT = REPO / "configs" / "health" / "power_box.yaml"


def frame(cmd, data):
    """A reply of the BMS: A5 01 cmd 08, eight data bytes, and the checksum."""
    body = bytes([0xA5, 0x01, cmd, 0x08, *data])
    assert len(body) == 12
    return body + bytes([sum(body) & 0xFF])


def decoder():
    """The decoder of rover_health, set up from the same YAML the bridge reads."""
    p = yaml.safe_load(LAYOUT.read_text(encoding="utf-8"))["power_box_bridge"]["ros__parameters"]
    return PacketDecoder(
        PacketSettings.of(
            prefix=p["packet_prefix"],
            version=p["packet_version"],
            separator=p["separator"],
            marker=p["marker"],
            names=p["field_names"],
            kinds=p["field_kinds"],
            scales=p["field_scales"],
            alarm_codes=tuple(p["alarm_codes"]),
            maximum_length=p["maximum_length"],
            cell_count=p["cell_count"],
        )
    )


@cache
def library():
    """The board built once for all tests: board_start puts it back to power up."""
    return HostBoard(CATALOGUE.board("power_box"))._lib


class Box:
    """The board on the PC. Time is in ms and is set by the caller: at(ms) runs the main loop."""

    def __init__(self, start_ms=0):
        self._lib = library()
        self._lib.board_start(b"udp", ctypes.c_uint32(start_ms))
        self.lines, self.requests, self._chunks = [], [], b""
        self.now = start_ms

    def bms(self, data, now=None):
        self._lib.board_receive(BMS_ID, bytes(data), len(data), ctypes.c_uint32(self._time(now)))

    def readings(
        self, sensor_mv=1000.0, battery_mv=2000.0, temperature=27.0, humidity=55.0, rssi=-61
    ):
        packed = struct.pack("<5f", sensor_mv, battery_mv, temperature, humidity, rssi)
        self._lib.board_receive(READINGS_ID, packed, len(packed), ctypes.c_uint32(self.now))

    def at(self, now):
        """Run the main loop at `now` ms and collect what the board sends."""
        self.now = now
        self._lib.board_tick(ctypes.c_uint32(now))
        ident, data = ctypes.c_uint32(), ctypes.create_string_buffer(MOST)
        while (length := self._lib.board_take(ctypes.byref(ident), data)) >= 0:
            if ident.value == REQUEST_ID:
                self.requests.append(data.raw[:length])
                continue
            self._chunks += data.raw[:length]
            if self._chunks.endswith(b"\0"):
                self.lines.append(self._chunks[:-1])
                self._chunks = b""

    def run(self, until, step=100):
        """Main loop every `step` ms from now to `until`."""
        for ms in range(self.now + step, until + 1, step):
            self.at(ms)

    def packets(self):
        return [decoder().decode(line) for line in self.lines]

    def buzzer(self):
        return bool(self._lib.board_output(b"buzzer"))

    def _time(self, now):
        return self.now if now is None else now
