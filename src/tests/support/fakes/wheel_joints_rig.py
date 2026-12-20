"""Fake neighbours of wheel_joints for the chain cases: the four wheel board nodes (hw/<w>/state,
hw/<w>/health and the commands they receive on hw/<w>/controls_command), the controller's
mobility/effort_cmd and the brake.

Example:
    rig = BoardsRig()
    with ros.running(rig.probe, node):
        rig.report()                              # every board ready
        rig.efforts = {"fr_drive": 1.0}           # published at 20 Hz
        wait_for(lambda: rig.last_duty("fr") == (0.0, 0.9), 10.0, "the duty")
"""

from diagnostic_msgs.msg import DiagnosticArray
from rover_drive_joints.joint_names import JOINTS
from rover_msgs.msg import BoardHeartbeat, Stm32BoardCommand, Stm32BoardState
from rover_node_kit.node.qos import LATCHED
from rover_node_kit.values.wheels import WHEELS
from rover_test_utils import Probe
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool


class BoardsRig:
    """One probe that plays the board nodes, the controller and the brake."""

    def __init__(self):
        self.probe = Probe("wheel_joints_rig")
        self.efforts = None  # {joint: effort} published at 20 Hz while set
        self.state = {
            w: self.probe.create_publisher(Stm32BoardState, f"hw/{w}/state", 100) for w in WHEELS
        }
        self.health = {
            w: self.probe.create_publisher(BoardHeartbeat, f"hw/{w}/health", LATCHED)
            for w in WHEELS
        }
        for wheel in WHEELS:
            self.probe.listen(f"hw/{wheel}/controls_command", Stm32BoardCommand, 5000)
        self.effort = self.probe.create_publisher(JointState, "mobility/effort_cmd", 10)
        self.brake = self.probe.create_publisher(Bool, "safety/brake", LATCHED)
        self.probe.listen("mobility/joint_health", DiagnosticArray, 1000)
        self.probe.listen("mobility/joint_states", JointState, 1000)
        self.probe.create_timer(0.05, self._publish)

    def _publish(self):
        if self.efforts is not None:
            self.effort.publish(self.effort_message(self.efforts))

    @staticmethod
    def effort_message(efforts):
        """mobility/effort_cmd with the efforts named, every other joint 0."""
        return JointState(name=list(JOINTS), effort=[float(efforts.get(j, 0.0)) for j in JOINTS])

    # -- the command side ----------------------------------------------------
    def commands(self, wheel):
        """(stamp s, steer duty, drive duty) of each command sent to a wheel board."""
        return [
            (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.motor1.duty, m.motor2.duty)
            for m in self.probe.messages(f"hw/{wheel}/controls_command")
        ]

    def last_duty(self, wheel):
        """(steer duty, drive duty) of the newest command, None before any."""
        found = self.commands(wheel)
        return found[-1][1:] if found else None

    # -- the board side ------------------------------------------------------
    def report(self, healthy=WHEELS, unready=(), flags=None):
        """The board nodes say which boards are ready. flags: wheel -> status bits set."""
        flags = flags or {}
        stamp = self.probe.get_clock().now().to_msg()
        for wheel in (*healthy, *unready):
            msg = BoardHeartbeat(
                board=wheel, ready=wheel not in unready, flags=flags.get(wheel, [])
            )
            msg.header.stamp = stamp
            self.health[wheel].publish(msg)

    # -- what came out -------------------------------------------------------
    def joint_states(self):
        """The JointState messages of mobility/joint_states."""
        return self.probe.messages("mobility/joint_states")

    def health(self):
        """The statuses of the newest mobility/joint_health by name, empty before any."""
        found = self.probe.messages("mobility/joint_health", last=1)
        return {st.name: st for st in found[0].status} if found else {}
