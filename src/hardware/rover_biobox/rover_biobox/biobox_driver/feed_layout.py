"""The feed header of the biobox board, laid out as configs/bio/biobox.yaml says.

Each frame on the feed socket is a header (type, capture_ms, sequence, jpeg_length) and then the
JPEG. The offsets and number types come from the board file, so a change there needs no change here.
"""

import struct
from dataclasses import dataclass

FIELDS = ("capture_ms", "sequence", "jpeg_length")
NUMBER_FORMATS = {
    "uint8": "<B",
    "uint16": "<H",
    "uint32": "<I",
}  # little endian, as the board sends


@dataclass(frozen=True)
class FeedHeader:
    """One frame's header: the board's uptime when it took the frame (ms), its count since power
    up, and the bytes of JPEG that follow."""

    capture_ms: int
    sequence: int
    jpeg_length: int


@dataclass(frozen=True)
class FeedLayout:
    """Where each header field sits. formats: (field, offset, struct format) in FIELDS order.

    Example:
        layout = FeedLayout.from_board(BoardFile.load().values)
        layout.parse_header(data)  # FeedHeader(capture_ms=..., sequence=..., jpeg_length=...)
    """

    port: int
    type: int
    header_bytes: int
    formats: tuple

    @classmethod
    def from_board(cls, board_values):
        """The layout from the board file's values: feed_port and the feed block."""
        feed = board_values["feed"]
        formats = tuple(
            (name, int(feed[name]["offset"]), NUMBER_FORMATS[feed[name]["type"]]) for name in FIELDS
        )
        return cls(
            int(board_values["feed_port"]), int(feed["type"]), int(feed["header_bytes"]), formats
        )

    @property
    def capture_wrap_ms(self):
        """ms after which capture_ms starts again from 0: the range of its number type."""
        fmt = next(fmt for name, _, fmt in self.formats if name == "capture_ms")
        return 2 ** (8 * struct.calcsize(fmt))

    def parse_header(self, data):
        """The FeedHeader in data, or a ValueError for a wrong length or type."""
        if len(data) != self.header_bytes:
            raise ValueError(f"a feed header is {self.header_bytes} bytes, got {len(data)}")
        if data[0] != self.type:
            raise ValueError(f"packet type {data[0]} on the feed, expected {self.type}")
        numbers = {
            name: struct.unpack_from(fmt, data, offset)[0] for name, offset, fmt in self.formats
        }
        return FeedHeader(**numbers)
