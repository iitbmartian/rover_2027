"""Fake neighbours of the arm controls: the operator's jog, the arm mode and the brake, the topics
of the three STM32 boards (hw/<board>/command read, hw/<board>/health played), and a fake arm behind
the two ODrive boards for arm_joints.

Example:
    rig = ArmBoardsRig()
    with ros.running(rig.probe, rig.arm, joint_control, arm_boards, arm_joints):
        rig.mode("joint")
        rig.jog = {"base": 1.0}                # published at 20 Hz
        wait_for(lambda: rig.last("base") is not None, 10.0, "the base")
"""

from rover_fakes.arm.fake_arm_node import FakeArmNode
from rover_msgs.msg import (
    ArmJog,
    ArmStatus,
    BoardHeartbeat,
    Stm32BoardCommand,
    Stm32ServoBoardCommand,
)
from rover_node_kit.node.qos import LATCHED
from rover_test_utils import Probe
from std_msgs.msg import Bool, String

PAIRS = ("wrist", "base")  # STM32 boards with two motors: duties
SERVO_BOARDS = ("gripper",)  # STM32 board with one motor and a servo: a duty and a servo position
ODRIVES = ("shoulder", "elbow")  # ODrive boards, moved by arm_joints
BOARDS = (*PAIRS, *SERVO_BOARDS)  # moved by arm_boards
COMMANDS = {
    **dict.fromkeys(PAIRS, Stm32BoardCommand),
    **dict.fromkeys(SERVO_BOARDS, Stm32ServoBoardCommand),
}


class ArmBoardsRig:
    """One probe that plays the operator, the arm mode, the brake and the reports of the boards."""

    def __init__(self):
        self.probe = Probe("arm_boards_rig")
        self.jog = None  # {axis: deflection} published at 20 Hz while set
        self.arm = FakeArmNode()  # the shoulder and the elbow, for the tests that run arm_joints
        self.healthy = dict.fromkeys(BOARDS, True)
        for board in BOARDS:
            self.probe.listen(f"hw/{board}/command", COMMANDS[board], 5000)
        self.probe.listen("arm/state", ArmStatus, LATCHED)
        self.jogs = self.probe.create_publisher(ArmJog, "arm/jog", 10)
        self.modes = self.probe.create_publisher(String, "arm/mode", LATCHED)
        self.brakes = self.probe.create_publisher(Bool, "safety/brake", LATCHED)
        # latched, as a board node publishes its verdict: arm_boards hears it after its start too
        self.health = {
            b: self.probe.create_publisher(BoardHeartbeat, f"hw/{b}/health", LATCHED)
            for b in BOARDS
        }
        self.probe.create_timer(0.05, self._jog)
        self.probe.create_timer(0.1, self._report)

    def _jog(self):
        if self.jog is not None:
            self.jogs.publish(ArmJog(**{axis: float(v) for axis, v in self.jog.items()}))

    def _report(self):
        now = self.probe.get_clock().now().to_msg()
        for board in BOARDS:
            report = BoardHeartbeat(board=board, ready=self.healthy[board])
            report.header.stamp = now
            self.health[board].publish(report)

    def mode(self, name):
        self.modes.publish(String(data=name))

    def brake(self, engaged):
        self.brakes.publish(Bool(data=engaged))

    def commands(self, board):
        """Every command sent to a board, in order."""
        return self.probe.messages(f"hw/{board}/command")

    def last(self, board):
        """The newest command of a board, None before any."""
        found = self.commands(board)
        return found[-1] if found else None

    def turn_rate(self, board):
        """turn/s at which the motor of the shoulder or the elbow turns now."""
        return self.arm.drives[board].turn_rate

    def state(self):
        """The newest arm/state, None before any."""
        found = self.probe.messages("arm/state", last=1)
        return found[0] if found else None
