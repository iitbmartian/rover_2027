"""The neighbours of arm_joints: a fake arm behind its two boards, the controls' arm/joint_cmd and
the brake.

Example:
    rig = ArmJointsRig()
    with ros.running(rig.probe, rig.arm, make_arm_joints()):
        rig.zero()
        rig.speed(shoulder=0.2)       # published at 50 Hz until the next call
        wait_for(lambda: rig.mode("shoulder") == "velocity", 5.0, "the motion")
"""

import math

from diagnostic_msgs.msg import DiagnosticArray
from rover_configs import ConfigFiles
from rover_fakes.arm.fake_arm_node import FakeArmNode
from rover_joints.arm.arm_joints_node import ArmJointsNode
from rover_msgs.msg import OdriveBoardCommand
from rover_msgs.srv import ArmSetZero
from rover_node_kit.node.qos import LATCHED
from rover_test_utils import Probe, wait_for
from rover_test_utils.params import file_overrides
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool

NAMES = {"shoulder": "shoulder_pitch_joint", "elbow": "elbow_pitch_joint"}
FILES = ("joints/arm/arm.yaml", "joints/arm/calibration/zero.yaml")


def make_arm_joints(**values):
    """arm_joints with the values of configs/joints/arm, some of them changed: a__b is a.b."""
    files = [ConfigFiles().path(name) for name in FILES]
    changed = {name.replace("__", "."): value for name, value in values.items()}
    return ArmJointsNode(parameter_overrides=file_overrides("arm_joints", *files, **changed))


class ArmJointsRig:
    """One probe that plays the controls and the brake and records what arm_joints says."""

    def __init__(self):
        self.arm = FakeArmNode()
        self.probe = Probe("arm_joints_rig")
        self.command = {}  # {joint: (velocity, position)} published at 50 Hz, none while empty
        self._commands = self.probe.create_publisher(JointState, "arm/joint_cmd", 10)
        self._brake = self.probe.create_publisher(Bool, "safety/brake", LATCHED)
        self.probe.listen("arm/joint_states", JointState, 1000)
        self.probe.listen("arm/joint_health", DiagnosticArray, 1000)
        for joint in NAMES:
            self.probe.listen(f"hw/{joint}/controls_command", OdriveBoardCommand, 5000)
        self.probe.create_timer(0.02, self._publish)

    def _publish(self):
        if self.command:
            msg = JointState(name=[NAMES[joint] for joint in self.command])
            msg.velocity = [float(v) for v, _ in self.command.values()]
            msg.position = [float(p) for _, p in self.command.values()]
            self._commands.publish(msg)

    def speed(self, **speeds):
        """Ask for speeds, rad/s by joint."""
        self.command = {joint: (v, math.nan) for joint, v in speeds.items()}

    def place(self, **angles):
        """Ask for angles, rad by joint."""
        self.command = {joint: (0.0, p) for joint, p in angles.items()}

    def brake(self, engaged):
        self._brake.publish(Bool(data=engaged))

    def zero(self, joint="", angle=None):
        """Call arm/set_zero."""
        request = ArmSetZero.Request(joint=joint, angle=[] if angle is None else [float(angle)])
        return self.probe.call(ArmSetZero, "arm/set_zero", request)

    def ready(self):
        """Wait until both boards are heard, and set both zeros."""
        wait_for(lambda: self.reason("shoulder") == self.reason("elbow") == "no zero", 10.0, "data")
        answer = self.zero()
        assert answer.success, answer.message
        self.speed(shoulder=0.0, elbow=0.0)
        wait_for(lambda: len(self.angles()) == 2, 5.0, "both joint states")

    def row(self, joint):
        """The values of a joint's newest health row, {} before any."""
        for msg in self.probe.messages("arm/joint_health", last=1):
            for status in msg.status:
                if status.name == NAMES[joint]:
                    return {v.key: v.value for v in status.values}
        return {}

    def mode(self, joint):
        return self.row(joint).get("mode")

    def reason(self, joint):
        return self.row(joint).get("reason")

    def angles(self):
        """{joint: rad} of the newest arm/joint_states."""
        short = {long: joint for joint, long in NAMES.items()}
        for msg in self.probe.messages("arm/joint_states", last=1):
            return {short[n]: p for n, p in zip(msg.name, msg.position, strict=True)}
        return {}

    def sent(self, joint):
        """Every command to the ODrive of a joint."""
        return self.probe.messages(f"hw/{joint}/controls_command")
