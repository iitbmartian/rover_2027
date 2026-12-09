"""Bench stand in for the wheel boards, the CAN driver and the board nodes.

hw/drive/duty -> four simulated boards -> hw/drive/wheel_state at the board period, and a can/health
that reports every wheel board healthy. No CAN bus is used. As wheel_sensor does, a board is not
READY from a boot until restarted_hold after its first heartbeat reply, so its wheel reads invalid.
"""

from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rover_msgs.msg import BoardHealth, CanHealth, WheelBoardState
from rover_node_kit.node.runner import NodeProcess
from rover_node_kit.values.wheels import WHEELS
from sensor_msgs.msg import JointState

from rover_fakes.wheels.wheel_board import FakeWheelBoard

TOPICS = {  # as in rover_can config/can_topics.yaml
    "duty_topic": "hw/drive/duty",
    "state_topic": "hw/drive/wheel_state",
    "health_topic": "can/health",
}
SIM_PERIOD = 0.005  # s


class FakeWheelsNode(Node):
    """Four FakeWheelBoard behind the topics of wheel_actuator, wheel_sensor and can_manager.

    Example:
        rclpy.spin(FakeWheelsNode())
    """

    def __init__(self, **node_kwargs):
        super().__init__("fake_wheels", **node_kwargs)
        steer = float(self.declare_parameter("initial_steer", 0.0).value)
        topics = {n: self.declare_parameter(n, v).value for n, v in TOPICS.items()}
        self.boards = {w: FakeWheelBoard(w, steer) for w in WHEELS}
        self.state_pub = self.create_publisher(WheelBoardState, topics["state_topic"], 100)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.health_pub = self.create_publisher(CanHealth, topics["health_topic"], latched)
        self.create_subscription(JointState, topics["duty_topic"], self.on_duty, 1)
        self.create_timer(SIM_PERIOD, self.simulate)
        self.create_timer(self.boards["fl"].settings["board_period"], self.publish_states)
        self.create_timer(0.5, self.publish_health)
        self.publish_health()

    def on_duty(self, msg):
        """Send each board its motors frame."""
        effort = dict(zip(msg.name, msg.effort, strict=False))
        now = self._seconds()
        for wheel, board in self.boards.items():
            frame = board.can.frame("motors")
            data = frame.encode(
                drive=effort.get(f"{wheel}_drive", 0.0),
                steer=effort.get(f"{wheel}_steer", 0.0),
                sequence=board.sequence % 255 + 1,
            )
            board.receive(frame.type, data, now)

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
            self.state_pub.publish(msg)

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
