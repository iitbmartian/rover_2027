"""The ROS side of a talk test: the driver process, and a node that commands it and listens."""

import signal
import subprocess
import time

import rclpy
from configs_values import CONFIG, DRIVER, DRIVER_FILE, NAMES_FILE, full, node_args, renamed
from rover_msgs.msg import CanFrame

BUS_FILE = DRIVER_FILE


class RosDriver:
    """Subclass it for a driver: give command(), ready() and send(), and fill `received`.

    A Wi-Fi board's suite provides its own subclass, see sample/suite/sample/test_talk.py.
    """

    def __init__(self):
        rclpy.init()
        self.node = rclpy.create_node("board_test")
        self.received = []  # (message type, data) as ROS got them
        self._process = None

    def command(self):
        raise NotImplementedError

    def send(self, layout, data):
        raise NotImplementedError

    def ready(self):
        raise NotImplementedError

    def start(self, limit=20.0):
        self._process = subprocess.Popen(self.command())
        deadline = time.monotonic() + limit
        while not self.ready():
            if time.monotonic() > deadline or self._process.poll() is not None:
                raise RuntimeError(f"the driver did not come up: {' '.join(self.command())}")
            self.spin(0.05)

    def spin(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.01)

    def stop(self, kill=False):
        """End the driver: asked to (SIGINT), or as a crash would (SIGKILL)."""
        if self._process is None or self._process.poll() is not None:
            return
        self._process.send_signal(signal.SIGKILL if kill else signal.SIGINT)
        try:
            self._process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            self._process.kill()
            self._process.wait()

    def close(self):
        self.stop()
        self.node.destroy_node()
        rclpy.shutdown()


class CanBusDriver(RosDriver):
    """rover_can_bus's can_bus node on vcan0, with the board's entry of the bus file."""

    def __init__(self, device, node_id, bus_file=BUS_FILE):
        super().__init__()
        self._device, self._node_id, self._bus_file = device, node_id, bus_file
        self._publisher = self.node.create_publisher(CanFrame, f"can/{device}/tx", 100)
        self.node.create_subscription(CanFrame, f"can/{device}/rx", self._frame, 1000)

    def command(self):
        # the executable itself: `ros2 run` would keep SIGKILL away from the node
        from ament_index_python.packages import get_package_prefix

        run = [f"{get_package_prefix('rover_can_bus')}/lib/rover_can_bus/can_bus", "--ros-args"]
        run += node_args(DRIVER)
        # the shipped settings hold no boards: configs/ gives them. Another file holds one board and
        # comes after the names and the shipped settings.
        if self._bus_file == BUS_FILE:
            files = [full(BUS_FILE)]
        else:
            files = [NAMES_FILE, renamed(DRIVER_FILE), self._bus_file]
        for file in files:
            run += ["--params-file", str(file)]
        # a board's topics are boards.yaml's: rover_configs writes them into the driver's own file,
        # which a test bus file stands in for
        for key in ("rx", "tx"):
            run += ["-p", f"{key}_topic:={CONFIG.topic_pattern(key)}"]
        run += ["-p", "channel:=vcan0"]
        return [*run, "-p", "rx_priority:=0", "-p", "tx_priority:=0"]

    def ready(self):
        publishers = self.node.count_publishers(f"can/{self._device}/rx")
        return self._publisher.get_subscription_count() and publishers

    def send(self, layout, data):
        frame = CanFrame(node_id=self._node_id, type=layout.type, length=len(data))
        frame.data = list(data.ljust(8, b"\0"))
        self._publisher.publish(frame)

    def _frame(self, frame):
        self.received.append((frame.type, bytes(frame.data[: frame.length])))
