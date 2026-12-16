"""Fake neighbours of the arm chain that still runs through the old nodes, the ODrives: the
operator's jog, the arm mode and the brake, the heartbeats of the two ODrives, and the bus side of
their boards. The wrist and the link base are tested through arm_boards (arm_boards_rig).

Example:
    rig = ArmRig()
    with ros.running(rig.probe, joint_control), rig.nodes():
        rig.mode("joint")
        rig.jog = {"shoulder": 1.0}            # published at 20 Hz
        wait_for(lambda: rig.last("shoulder") is not None, 10.0, "the shoulder")
"""

from contextlib import ExitStack, contextmanager

from board_case_nodes import actuator_argv
from rcl_interfaces.srv import GetParameters
from rover_msgs.msg import ArmJog, CanFrame, OdriveStatus
from rover_node_kit.node.qos import LATCHED
from rover_test_utils import NodeProcess, Probe, wait_for
from std_msgs.msg import Bool, String

BOARDS = ("shoulder", "elbow")
ODRIVES = BOARDS
# the frame type that carries a board's motion, and its data length in the cases
MOTION = {"shoulder": (13, 8), "elbow": (13, 8)}


class ArmRig:
    """One probe that plays the operator, the arm mode, the brake and the ODrive heartbeats."""

    def __init__(self):
        self.probe = Probe("arm_chain_rig")
        self.jog = None  # {axis: deflection} published at 20 Hz while set
        self.status = {"shoulder": "ready", "elbow": "ready"}  # ready, idle or none
        for board in BOARDS:
            self.probe.listen(f"can/{board}/tx", CanFrame, 5000)
        self.jogs = self.probe.create_publisher(ArmJog, "arm/jog", 10)
        self.modes = self.probe.create_publisher(String, "arm/mode", LATCHED)
        self.brakes = self.probe.create_publisher(Bool, "safety/brake", LATCHED)
        self.reports = {
            b: self.probe.create_publisher(OdriveStatus, f"hw/arm/{b}/odrive_status", 100)
            for b in ODRIVES
        }
        self.probe.create_timer(0.05, self._jog)
        self.probe.create_timer(0.1, self._status)

    def _jog(self):
        if self.jog is not None:
            self.jogs.publish(ArmJog(**{axis: float(v) for axis, v in self.jog.items()}))

    def _status(self):
        for board, says in self.status.items():
            if says != "none":
                ready = says == "ready"
                msg = OdriveStatus(axis=board, axis_state=8 if ready else 1, ready=ready)
                msg.header.stamp = self.probe.get_clock().now().to_msg()
                self.reports[board].publish(msg)

    def mode(self, name):
        self.modes.publish(String(data=name))

    def brake(self, engaged):
        self.brakes.publish(Bool(data=engaged))

    def frames(self, board, kind):
        """The data bytes of each frame of a type sent to a board, in order."""
        return [
            bytes(m.data[: m.length])
            for m in self.probe.messages(f"can/{board}/tx")
            if m.type == kind
        ]

    def last(self, board, kind=None):
        """The newest frame of the board's motion type (or `kind`), None before any."""
        found = self.frames(board, kind or MOTION[board][0])
        return found[-1] if found else None

    @contextmanager
    def nodes(self):
        """The two actuator nodes as processes, up and matched with this rig."""
        with ExitStack() as stack:
            for board in BOARDS:
                stack.enter_context(NodeProcess(actuator_argv(board)))
            wait_for(
                lambda: all(self.probe.count_publishers(f"can/{b}/tx") for b in BOARDS),
                25.0,
                "the ODrive actuator nodes",
            )
            for board in BOARDS:
                request = f"/{board}_actuator/get_parameters"
                self.probe.call(GetParameters, request, GetParameters.Request(), 10.0)
            yield
