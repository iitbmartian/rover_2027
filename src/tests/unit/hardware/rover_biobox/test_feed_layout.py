"""FeedLayout reads the feed header as configs/bio/biobox.yaml lays it out."""

import struct

import pytest
from rover_biobox.biobox_driver.feed_layout import FeedHeader, FeedLayout
from rover_biobox.settings import BoardFile

pytestmark = pytest.mark.unit

MAX_UINT32 = 2**32 - 1


@pytest.fixture(scope="module")
def layout():
    return FeedLayout.from_board(BoardFile.load().values)


def header(kind, capture_ms, sequence, jpeg_length):
    """A header packed by hand at the offsets of INTERFACE.md."""
    return struct.pack("<BIII", kind, capture_ms, sequence, jpeg_length)


def test_the_layout_matches_the_board_file(layout):
    values = BoardFile.load().values
    assert layout.port == values["feed_port"] == 5000
    assert layout.type == values["feed"]["type"] == 16
    assert layout.header_bytes == values["feed"]["header_bytes"] == 13


def test_a_header_is_read_at_the_board_file_offsets(layout):
    parsed = layout.parse_header(header(16, 1234, 56, 789))
    assert parsed == FeedHeader(capture_ms=1234, sequence=56, jpeg_length=789)


def test_the_largest_uint32_values_are_read_whole(layout):
    parsed = layout.parse_header(header(16, MAX_UINT32, MAX_UINT32, MAX_UINT32))
    assert parsed == FeedHeader(MAX_UINT32, MAX_UINT32, MAX_UINT32)


def test_a_wrong_type_is_refused(layout):
    with pytest.raises(ValueError, match="type 3"):
        layout.parse_header(header(3, 1, 2, 3))


@pytest.mark.parametrize("size", [0, 12, 14])
def test_a_header_of_the_wrong_length_is_refused(layout, size):
    data = header(16, 1, 2, 3).ljust(14, b"\0")[:size]
    with pytest.raises(ValueError, match="13"):
        layout.parse_header(data)


def test_offsets_come_from_the_board_file_not_the_code():
    values = {
        "feed_port": 7000,
        "feed": {
            "type": 9,
            "header_bytes": 13,
            "jpeg_length": {"offset": 1, "type": "uint32"},
            "sequence": {"offset": 5, "type": "uint32"},
            "capture_ms": {"offset": 9, "type": "uint32"},
        },
    }
    moved = FeedLayout.from_board(values)
    assert moved.parse_header(header(9, 100, 2, 3)) == FeedHeader(3, 2, 100)


def test_the_uptime_wraps_at_the_size_of_its_board_file_type(layout):
    assert layout.capture_wrap_ms == 2**32
    values = {
        "feed_port": 7000,
        "feed": {
            "type": 9,
            "header_bytes": 7,
            "capture_ms": {"offset": 1, "type": "uint16"},
            "sequence": {"offset": 3, "type": "uint16"},
            "jpeg_length": {"offset": 5, "type": "uint16"},
        },
    }
    assert FeedLayout.from_board(values).capture_wrap_ms == 2**16
