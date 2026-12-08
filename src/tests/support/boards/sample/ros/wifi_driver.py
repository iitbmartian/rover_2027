"""The sample's Wi-Fi driver: packets on sample/tx go to the board, its packets to sample/rx."""

import select
import socket

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import UInt8MultiArray


class WifiDriver(Node):
    def __init__(self):
        super().__init__("sample_wifi_driver")
        udp = self.declare_parameter("protocol", "udp").value == "udp"
        port = self.declare_parameter("port", 0).value
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM if udp else socket.SOCK_STREAM)
        self._sock.connect(("127.0.0.1", port))
        self._buffer = b""
        self._publisher = self.create_publisher(UInt8MultiArray, "sample/rx", 100)
        self.create_subscription(UInt8MultiArray, "sample/tx", self._send, 100)
        self.create_timer(0.005, self._receive)

    def _send(self, message):
        self._sock.sendall(bytes(message.data))

    def _receive(self):
        if not select.select([self._sock], [], [], 0)[0]:
            return
        self._buffer += self._sock.recv(2048)
        while len(self._buffer) >= 2 and len(self._buffer) >= 2 + self._buffer[1]:
            end = 2 + self._buffer[1]
            self._publisher.publish(UInt8MultiArray(data=list(self._buffer[:end])))
            self._buffer = self._buffer[end:]


def main():
    rclpy.init()
    try:
        rclpy.spin(WifiDriver())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
