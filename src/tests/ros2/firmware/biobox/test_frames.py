"""The messages of the control socket, and the header of a camera frame, against configs/bio."""

import struct

import pytest
import yaml
from board_tests.codec import REPO
from board_tests.host import HostBoard
from board_tests.suites import BoardSuite, FramesSuite

pytestmark = pytest.mark.ros


class TestFrames(FramesSuite):
    name = "biobox"


class TestFeedHeader(BoardSuite):
    """The feed is not a control message, so host.cpp lets the test read its header bytes."""

    name = "biobox"

    @pytest.fixture(scope="class")
    def feed(self):
        text = (REPO / "configs" / "bio" / "biobox.yaml").read_text(encoding="utf-8")
        return yaml.safe_load(text)["biobox"]["ros__parameters"]["feed"]

    @pytest.fixture(scope="class")
    def host(self):
        return HostBoard(self.board)

    def test_the_header_is_what_ros_reads(self, host, feed):
        sent = [123456, 7, 40000]
        header = host.encode("feed_header", sent)
        assert len(header) == feed["header_bytes"]
        assert header[0] == feed["type"]
        for name, value in zip(("capture_ms", "sequence", "jpeg_length"), sent, strict=True):
            assert feed[name]["type"] == "uint32"
            assert struct.unpack_from("<I", header, feed[name]["offset"])[0] == value

    def test_the_largest_numbers_fit(self, host):
        most = 2**32 - 1
        header = host.encode("feed_header", [most, most, most])
        assert struct.unpack_from("<III", header, 1) == (most, most, most)
