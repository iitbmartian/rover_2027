"""Bench stand in for the wheel boards, the CAN driver and the board nodes.

hw/drive/<w>/duty -> four simulated boards -> hw/drive/<w>/wheel_state at the board period, and a
a health topic that reports every wheel board healthy, all without a CAN bus. As the wheel sensor
nodes do, a board turns READY restarted_hold after its first heartbeat reply following a boot.
"""

from functools import partial

from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from rover_msgs.msg import BoardHealth, CanHealth, WheelBoardState
from rover_node_kit.node.runner import NodeProcess
from rover_node_kit.values.wheels import WHEELS
from sensor_msgs.msg import JointState

from rover_fakes.wheels.wheel_board import FakeWheelBoard

TOPICS = (
    "duty_topic",
    "state_topic",
    "health_topic",
)  # set in configs/can/names.yaml, {w} is the wheel
SIM_PERIOD = 0.005  # s


class FakeWheelsNode(Node):
    """Four FakeWheelBoard behind the topics of the wheel nodes (fr_sensor, ...) and can_manager.

    Example:
        rclpy.spin(FakeWheelsNode())
    """

    def __init__(self, **node_kwargs):
        super().__init__("fake_wheels", **node_kwargs)
        steer = float(self.declare_parameter("initial_steer", 0.0).value)
        topics = {n: self._name(n) for n in TOPICS}
        self.boards = {w: FakeWheelBoard(w, steer) for w in WHEELS}
        self.state_pubs = {
            w: self.create_publisher(
                WheelBoardState, self._wheel_topic(topics, "state_topic", w), 100
            )
            for w in WHEELS
        }
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.health_pub = self.create_publisher(CanHealth, topics["health_topic"], latched)
        for w in WHEELS:
            topic = self._wheel_topic(topics, "duty_topic", w)
            self.create_subscription(JointState, topic, partial(self.on_duty, w), 1)
        self.create_timer(SIM_PERIOD, self.simulate)
        self.create_timer(self.boards["fl"].settings["board_period"], self.publish_states)
        self.create_timer(0.5, self.publish_health)
        self.publish_health()

    def _name(self, parameter):
        value = self.declare_parameter(parameter, Parameter.Type.STRING).value
        if value is None:
            raise ValueError(
                f"parameter {parameter} is not set; it belongs in configs/can/names.yaml"
            )
        return value

    @staticmethod
    def _wheel_topic(topics, name, wheel):
        """The topic of one wheel; ValueError for a name without {w}, which all four would share."""
        template = topics[name]
        if "{w}" not in template:
            raise ValueError(f"parameter {name} must hold {{w}}, got '{template}'")
        return template.replace("{w}", wheel)

    def on_duty(self, wheel, msg):
        """Send the board of `wheel` its motors frame."""
        effort = dict(zip(msg.name, msg.effort, strict=False))
        board = self.boards[wheel]
        frame = board.can.frame("motors")
        data = frame.encode(
            drive=effort.get(f"{wheel}_drive", 0.0),
            steer=effort.get(f"{wheel}_steer", 0.0),
            sequence=board.sequence % 255 + 1,
        )
        board.receive(frame.type, data, self._seconds())

    def simulate(self):
        now = self._seconds()
        for board in self.boards.values():
            board.step(SIM_PERIOD, now)

    def publish_states(self):
        stamp = self.get_clock().now().to_msg()
        for wheel, board in self.boards.items():
            if board.silent:
                continue
            msg = WheelBoardState(wheel=wheel, flags=self._flags(board, self._seconds()))
            msg.header.stamp = stamp
            msg.drive_velocity = float(board.drive.vel)
            msg.steer_angle = float(board.steer.pos)
            self.state_pubs[wheel].publish(msg)

    @staticmethod
    def _flags(board, now):
        left, right = board.limits
        flags = 0 if board.restarted(now) else WheelBoardState.READY
        flags |= WheelBoardState.LIMIT_LEFT if left else 0
        return flags | (WheelBoardState.LIMIT_RIGHT if right else 0)

    def publish_health(self):
        """Ask each board for its heartbeat, as can_manager does, and report them."""
        for board in self.boards.values():
            beat = board.type_of("heartbeat")
            board.receive(beat, FakeWheelBoard.request(0, 0), self._seconds())
        boards = [
            BoardHealth(
                name=w, state=BoardHealth.LOST if b.silent or b.mute else BoardHealth.HEALTHY
            )
            for w, b in self.boards.items()
        ]
        self.health_pub.publish(CanHealth(boards=boards))

    def _seconds(self):
        return self.get_clock().now().nanoseconds * 1e-9


def main():
    NodeProcess.run(FakeWheelsNode)
