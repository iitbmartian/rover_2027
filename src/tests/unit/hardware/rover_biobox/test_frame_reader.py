"""FrameReader cuts header + JPEG packets out of the feed's byte stream."""

import struct

import pytest
from rover_biobox.biobox_driver.feed_layout import FeedHeader, FeedLayout
from rover_biobox.biobox_driver.frame_reader import FrameReader, OutOfStep
from rover_biobox.settings import BoardFile

pytestmark = pytest.mark.unit

MAX_JPEG = 1000


def reader():
    return FrameReader(FeedLayout.from_board(BoardFile.load().values), MAX_JPEG)


def packet(sequence, jpeg, kind=16, capture_ms=100):
    return struct.pack("<BIII", kind, capture_ms, sequence, len(jpeg)) + jpeg


def test_one_whole_frame_in_one_read():
    assert reader().feed(packet(4, b"jpeg")) == [(FeedHeader(100, 4, 4), b"jpeg")]


def test_a_header_split_over_reads_waits_for_the_rest():
    cut = reader()
    data = packet(1, b"abc")
    assert cut.feed(data[:5]) == []
    assert cut.feed(data[5:11]) == []
    assert cut.feed(data[11:]) == [(FeedHeader(100, 1, 3), b"abc")]


def test_a_jpeg_in_pieces_is_joined():
    cut = reader()
    data = packet(2, b"0123456789")
    assert cut.feed(data[:15]) == []
    assert cut.feed(data[15:18]) == []
    assert cut.feed(data[18:]) == [(FeedHeader(100, 2, 10), b"0123456789")]


def test_two_frames_and_a_part_in_one_read():
    cut = reader()
    third = packet(3, b"c")
    frames = cut.feed(packet(1, b"a") + packet(2, b"bb") + third[:4])
    assert [(h.sequence, j) for h, j in frames] == [(1, b"a"), (2, b"bb")]
    assert cut.feed(third[4:]) == [(FeedHeader(100, 3, 1), b"c")]


def test_an_empty_jpeg_is_a_frame():
    assert reader().feed(packet(5, b"")) == [(FeedHeader(100, 5, 0), b"")]


def test_a_wrong_type_is_out_of_step():
    with pytest.raises(OutOfStep, match="type 3"):
        reader().feed(packet(1, b"a", kind=3))


def test_an_absurd_jpeg_length_is_out_of_step():
    data = struct.pack("<BIII", 16, 0, 0, MAX_JPEG + 1)
    with pytest.raises(OutOfStep, match="1001"):
        reader().feed(data)


def test_the_largest_allowed_jpeg_is_a_frame():
    jpeg = bytes(MAX_JPEG)
    assert reader().feed(packet(1, jpeg))[0][1] == jpeg
