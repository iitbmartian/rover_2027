"""The control socket against a stand-in for the driver of src/controls/bio.

The sample board's packet bridge carries [type, length, data] between the board's TCP socket and the
topics biobox/tx and biobox/rx. Give TalkSuite.make_driver the real driver when it exists.
"""

import shutil
import subprocess
import sys

import pytest
from board_tests.codec import REPO
from board_tests.compiler import require
from board_tests.drivers import RosDriver
from board_tests.suites import BoardSuite
from board_tests.talk import TalkSuite
from std_msgs.msg import UInt8MultiArray

BRIDGE = REPO / "src" / "tests" / "support" / "boards" / "sample" / "ros" / "wifi_driver.py"

pytestmark = pytest.mark.ros


class PacketBridge(RosDriver):
    """BRIDGE, with its topics renamed to biobox/tx and biobox/rx."""

    def __init__(self, port):
        super().__init__()
        remap = ["-r", "sample/tx:=biobox/tx", "-r", "sample/rx:=biobox/rx"]
        self._run = [sys.executable, str(BRIDGE), "--ros-args", "-p", "protocol:=tcp"]
        self._run += ["-p", f"port:={port}", *remap]
        self._publisher = self.node.create_publisher(UInt8MultiArray, "biobox/tx", 100)
        self.node.create_subscription(UInt8MultiArray, "biobox/rx", self._packet, 100)

    def command(self):
        return self._run

    def ready(self):
        return self._publisher.get_subscription_count() and self.node.count_publishers("biobox/rx")

    def send(self, layout, data):
        self._publisher.publish(UInt8MultiArray(data=[layout.type, len(data), *data]))

    def _packet(self, message):
        self.received.append((message.data[0], bytes(message.data[2:])))


class TestTalk(TalkSuite):
    name = "biobox"

    def make_driver(self, board_port):
        return PacketBridge(board_port)


class TestLogic(BoardSuite):
    """logic_test.cpp: timeouts, packets cut from a stream and the feed pace, time set by hand."""

    name = "biobox"

    def test_the_logic_passes_its_own_tests(self, tmp_path):
        require(shutil.which("g++"), "no g++", "BOARD_BUILD_REQUIRED")
        sources = [self.board.suite / "logic_test.cpp"]
        sources += [self.board.folder / source for source in self.board.sources]
        program = tmp_path / "logic_test"
        command = ["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", f"-I{self.board.folder}"]
        built = subprocess.run(
            [*command, *map(str, sources), "-o", str(program)], capture_output=True, text=True
        )
        assert built.returncode == 0, built.stderr
        ran = subprocess.run([str(program)], capture_output=True, text=True)
        assert ran.returncode == 0, ran.stdout
        assert "all tests passed" in ran.stdout
