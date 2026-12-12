"""JpegCodec: what is encoded comes back, and bad bytes never raise."""

import numpy as np
import pytest
from rover_node_kit.image.jpeg import JpegCodec

pytestmark = pytest.mark.unit


def test_a_frame_comes_back_with_its_size_and_colour():
    frame = np.full((48, 64, 3), (10, 200, 50), dtype=np.uint8)
    out = JpegCodec.decode(JpegCodec.encode(frame, quality=90))
    assert out.shape == frame.shape
    assert np.abs(out.astype(int) - frame.astype(int)).mean() < 5


def test_lower_quality_gives_fewer_bytes():
    frame = np.random.default_rng(1).integers(0, 255, (120, 160, 3), dtype=np.uint8)
    assert len(JpegCodec.encode(frame, 20)) < len(JpegCodec.encode(frame, 90))


@pytest.mark.parametrize("data", [b"", b"not a jpeg", bytearray(b"\xff\xd8\x00")])
def test_bad_bytes_decode_to_nothing(data):
    assert JpegCodec.decode(data) is None
