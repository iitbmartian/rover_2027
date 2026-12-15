"""Bench stand in for the CAN driver and the four wheel boards.

can/<w>/tx (what the board nodes send) -> four FakeWheelBoard -> can/<w>/rx (what the boards send),
as CanFrame on the topics of the driver. A board answers a heartbeat request with its reply, takes
the motors frame with its 200 ms timeout, sends the sensors frame at the board period and a limit
frame when a limit switch changes. As the firmware does, a board reports `restarted` until
restarted_hold after its first heartbeat reply following a boot. The real board nodes of
rover_can_boards run on it, and wheel_boards on them.
"""

from rclpy.node import Node
from rclpy.parameter import Parameter
from rover_msgs.msg import CanFrame
from rover_node_kit.node.runner import NodeProcess
from rover_node_kit.values.wheels import WHEELS

from rover_fakes.wheels.wheel_board import FakeWheelBoard

SIM_PERIOD = 0.005  # s
FRAME_DEPTH = 1000


class FakeWheelsNode(Node):
    """Four FakeWheelBoard on the driver's board topics; rx_topic and tx_topic are the patterns of
    defaults.topics in configs/can/boards.yaml, with {device} the wheel.

    Example:
        rclpy.spin(FakeWheelsNode())
    """

    def __init__(self, **node_kwargs):
        super().__init__("fake_wheels", **node_kwargs)
        steer = float(self.declare_parameter("initial_steer", 0.0).value)
        rx, tx = self._name("rx_topic"), self._name("tx_topic")
        self.boards = {w: FakeWheelBoard(w, steer) for w in WHEELS}
        self.frames_out = {
            w: self.create_publisher(CanFrame, self._topic(rx, w), FRAME_DEPTH) for w in WHEELS
        }
        for w in WHEELS:
            self.create_subscription(
                CanFrame, self._topic(tx, w), lambda msg, w=w: self.on_frame(w, msg), FRAME_DEPTH
            )
        self.create_timer(SIM_PERIOD, self.simulate)
        self.create_timer(self.boards["fl"].settings["board_period"], self.send_sensors)

    def _name(self, parameter):
        value = self.declare_parameter(parameter, Parameter.Type.STRING).value
        if value is None:
            raise ValueError(
                f"parameter {parameter} is not set; it comes from defaults.topics of "
                "configs/can/boards.yaml"
            )
        return value

    @staticmethod
    def _topic(template, wheel):
        """The topic of one wheel; ValueError for a name without {device}, which all four would
        share."""
        if "{device}" not in template:
            raise ValueError(f"a board topic must hold {{device}}, got '{template}'")
        return template.replace("{device}", wheel)

    def on_frame(self, wheel, msg):
        """A frame sent to the board of `wheel`: its replies go out on can/<wheel>/rx."""
        board = self.boards[wheel]
        if msg.node_id != board.node_id:
            return
        data = bytes(msg.data[: msg.length])
        for kind, reply in board.receive(msg.type, data, self._seconds()):
            self.send(wheel, kind, reply)

    def send(self, wheel, kind, data):
        """One frame from the board of `wheel`."""
        board = self.boards[wheel]
        msg = CanFrame(node_id=board.node_id, type=kind, length=len(data))
        msg.data = list(bytes(data).ljust(8, b"\0"))
        msg.header.stamp = self.get_clock().now().to_msg()
        self.frames_out[wheel].publish(msg)

    def simulate(self):
        """Move the motors; send the limit frames of a changed switch."""
        now = self._seconds()
        for wheel, board in self.boards.items():
            for kind, data in board.step(SIM_PERIOD, now):
                self.send(wheel, kind, data)

    def send_sensors(self):
        """The sensors frame of every board that is not silent."""
        for wheel, board in self.boards.items():
            if not board.silent:
                kind, data = board.sensors()
                self.send(wheel, kind, data)

    def _seconds(self):
        return self.get_clock().now().nanoseconds * 1e-9


def main():
    NodeProcess.run(FakeWheelsNode)
