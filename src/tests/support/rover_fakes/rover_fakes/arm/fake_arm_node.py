"""fake_arm: the two ODrive boards of the arm and what they turn, without a bus.

It reads hw/<b>/controls_command, the topic arm_joints writes, and publishes hw/<b>/state and
hw/<b>/health as the board nodes of rover_can_boards do. It stands in for the command mux too.

    ros2 run rover_fakes fake_arm
"""

import math

from rclpy.node import Node
from rover_msgs.msg import BoardHeartbeat, OdriveBoardCommand, OdriveBoardState
from rover_node_kit.node.qos import LATCHED
from rover_node_kit.node.runner import NodeProcess

from rover_fakes.arm.fake_odrive import FakeOdrive

START_TURNS = {"shoulder": 0.31, "elbow": -0.42}  # each ODrive starts somewhere in its first turn
STEP = 0.01  # s
REPORT = 0.1  # s between two states, the rate of the stored settings
HEALTH = 0.5  # s


class FakeArmNode(Node):
    """Two FakeOdrive, stepped by a timer.

    Attributes:
        drives: {board: FakeOdrive}, to fail, hold or restart one.
        silent: the boards whose state does not go out, as with a cut cable.
        ready: {board: bool} of hw/<b>/health.

    Example:
        arm = FakeArmNode()
        arm.drives["elbow"].fail(0x40)
        arm.silent.add("shoulder")
    """

    def __init__(self, **node_kwargs):
        super().__init__("fake_arm", **node_kwargs)
        self.drives = {board: FakeOdrive(turns) for board, turns in START_TURNS.items()}
        self.silent = set()
        self.ready = dict.fromkeys(self.drives, True)
        self._states, self._healths = {}, {}
        for board, drive in self.drives.items():
            topic = f"hw/{board}/controls_command"
            self.create_subscription(OdriveBoardCommand, topic, drive.receive, 10)
            self._states[board] = self.create_publisher(OdriveBoardState, f"hw/{board}/state", 10)
            health = self.create_publisher(BoardHeartbeat, f"hw/{board}/health", LATCHED)
            self._healths[board] = health
        self.create_timer(STEP, self.step)
        self.create_timer(REPORT, self.report)
        self.create_timer(HEALTH, self.report_health)

    def step(self):
        """Both axes move on."""
        for drive in self.drives.values():
            drive.step(STEP)

    def report(self):
        """The state of each axis that is not silent."""
        now = self.get_clock().now().to_msg()
        for board in self.drives.keys() - self.silent:
            drive = self.drives[board]
            msg = OdriveBoardState(board=board, estimate_stamp=now)
            msg.header.stamp = now
            msg.axis_error, msg.axis_state = drive.error, drive.state
            msg.procedure_result = drive.result
            msg.position_estimate, msg.velocity_estimate = drive.turns, drive.turn_rate
            self._states[board].publish(msg)

    def report_health(self):
        """hw/<b>/health of both boards."""
        for board, publisher in self._healths.items():
            msg = BoardHeartbeat(board=board, ready=self.ready[board])
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.reason = "" if msg.ready else "the fake is told so"
            msg.heartbeat_delay = msg.last_age = math.nan
            msg.restarted, msg.protocol_version, msg.config_hash = -1, -1, -1
            publisher.publish(msg)


def main():
    """ros2 run rover_fakes fake_arm."""
    NodeProcess.run(FakeArmNode)
