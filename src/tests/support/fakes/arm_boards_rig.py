"""Fake neighbours of arm_boards: the operator's jog, the arm mode and the brake, and the five arm
board topics (hw/<board>/command read, hw/<board>/health and hw/<board>/state played).

Example:
    rig = ArmBoardsRig()
    with ros.running(rig.probe, joint_control, arm_boards):
        rig.mode("joint")
        rig.jog = {"base": 1.0}                # published at 20 Hz
        wait_for(lambda: rig.last("base") is not None, 10.0, "the base")
"""

import math

from rover_msgs.msg import (
    ArmJog,
    ArmStatus,
    BoardHeartbeat,
    OdriveBoardCommand,
    OdriveBoardState,
    Stm32BoardCommand,
    Stm32ServoBoardCommand,
)
from rover_node_kit.node.qos import LATCHED
from rover_test_utils import Probe
from std_msgs.msg import Bool, String

PAIRS = ("wrist", "base")  # STM32 boards with two motors: duties
SERVO_BOARDS = ("gripper",)  # STM32 board with one motor and a servo: a duty and a servo position
ODRIVES = ("shoulder", "elbow")  # ODrive boards: axis velocity
BOARDS = (*PAIRS, *SERVO_BOARDS, *ODRIVES)
COMMANDS = {
    **dict.fromkeys(PAIRS, Stm32BoardCommand),
    **dict.fromkeys(SERVO_BOARDS, Stm32ServoBoardCommand),
    **dict.fromkeys(ODRIVES, OdriveBoardCommand),
}


class ArmBoardsRig:
    """One probe that plays the operator, the arm mode, the brake and the five boards' reports."""

    def __init__(self):
        self.probe = Probe("arm_boards_rig")
        self.jog = None  # {axis: deflection} published at 20 Hz while set
        self.status = {"shoulder": "ready", "elbow": "ready"}  # ready, idle or none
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
        self.states = {
            b: self.probe.create_publisher(OdriveBoardState, f"hw/{b}/state", 10) for b in ODRIVES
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
        for board, says in self.status.items():
            if says != "none":
                ready = says == "ready"
                state = OdriveBoardState(
                    board=board,
                    axis_error=0,
                    axis_state=8 if ready else 1,
                    procedure_result=0,
                )
                state.header.stamp = now
                self.states[board].publish(state)

    def mode(self, name):
        self.modes.publish(String(data=name))

    def brake(self, engaged):
        self.brakes.publish(Bool(data=engaged))

    def commands(self, board):
        """Every command sent to a board, in order."""
        return self.probe.messages(f"hw/{board}/command")

    def motions(self, board):
        """The commands of a board that carry a motion: every STM32 command, and the ODrive ones
        with a velocity."""
        found = self.commands(board)
        if board not in ODRIVES:
            return found
        return [m for m in found if not math.isnan(m.input_velocity)]

    def last(self, board):
        """The newest motion command of a board, None before any."""
        found = self.motions(board)
        return found[-1] if found else None

    def state(self):
        """The newest arm/state, None before any."""
        found = self.probe.messages("arm/state", last=1)
        return found[0] if found else None
