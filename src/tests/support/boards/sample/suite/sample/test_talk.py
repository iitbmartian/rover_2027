import sys
from pathlib import Path

import pytest
from board_tests.drivers import RosDriver
from board_tests.talk import TalkSuite
from std_msgs.msg import UInt8MultiArray

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sample_board import CATALOGUE, SAMPLE  # noqa: E402

pytestmark = pytest.mark.ros


class WifiDriver(RosDriver):
    """ros/wifi_driver.py, which carries packets of [type, length, data]."""

    def __init__(self, protocol, port):
        super().__init__()
        self._run = [sys.executable, str(SAMPLE / "ros" / "wifi_driver.py"), "--ros-args"]
        self._run += ["-p", f"protocol:={protocol}", "-p", f"port:={port}"]
        self._publisher = self.node.create_publisher(UInt8MultiArray, "sample/tx", 100)
        self.node.create_subscription(UInt8MultiArray, "sample/rx", self._packet, 100)

    def command(self):
        return self._run

    def ready(self):
        return self._publisher.get_subscription_count() and self.node.count_publishers("sample/rx")

    def send(self, layout, data):
        self._publisher.publish(UInt8MultiArray(data=[layout.type, len(data), *data]))

    def _packet(self, message):
        self.received.append((message.data[0], bytes(message.data[2:])))


class TestCan(TalkSuite):
    name = "sample"
    catalogue = CATALOGUE


class TestUdp(TestCan):
    link = "udp"

    def make_driver(self, board_port):
        return WifiDriver(self.link, board_port)


class TestTcp(TestUdp):
    link = "tcp"
