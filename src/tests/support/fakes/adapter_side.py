"""The controller side of a drive adapter test: efforts out, joint states and health in.

Example:
    side = AdapterSide("sim_side")
    with ros.running(adapter, side.probe):
        side.keep_commanding(steer=0.2, drive=0.5)
        wait_for(side.published, 10, "joint states")
"""

from diagnostic_msgs.msg import DiagnosticArray
from rover_drive_joints.joint_names import DRIVE_JOINTS, JOINTS, STEER_JOINTS
from rover_test_utils import Probe
from sensor_msgs.msg import JointState

EFFORT = "mobility/effort_cmd"
STATES = "mobility/joint_states"
HEALTH = "mobility/joint_health"


class AdapterSide:
    """One probe that plays wheel_controller towards an adapter."""

    def __init__(self, name):
        self.probe = Probe(name)
        self.effort = self.probe.create_publisher(JointState, EFFORT, 10)
        self.probe.listen(STATES, JointState, 100)
        self.probe.listen(HEALTH, DiagnosticArray, 100)

    @staticmethod
    def command(steer, drive, stamp=None, wheels=None):
        """A JointState of efforts: every steering joint at `steer`, every drive joint at `drive`,
        zero for a wheel that is not in `wheels`."""
        wheels = wheels or [j.split("_")[0] for j in STEER_JOINTS]
        msg = JointState(name=list(JOINTS))
        msg.effort = [
            float((steer if j in STEER_JOINTS else drive) if j.split("_")[0] in wheels else 0.0)
            for j in JOINTS
        ]
        if stamp is not None:
            msg.header.stamp = stamp
        return msg

    def send(self, steer=0.0, drive=0.0, wheels=None, stamp=None):
        """Publish one effort message."""
        self.effort.publish(self.command(steer, drive, stamp, wheels))

    def keep_commanding(self, steer=0.0, drive=0.0, period=0.02):
        """Publish the same effort each period. Returns the timer."""
        return self.probe.create_timer(period, lambda: self.send(steer, drive))

    def peers(self):
        """True once the effort topic has a subscriber."""
        return self.effort.get_subscription_count() > 0

    def joint_states(self):
        """The JointState messages of mobility/joint_states."""
        return self.probe.messages(STATES)

    def published(self):
        """True once a joint state came."""
        return bool(self.joint_states())

    def latest(self):
        """The newest joint state as (position, velocity) by joint name."""
        msg = self.joint_states()[-1]
        return dict(zip(msg.name, msg.position, strict=False)), dict(
            zip(msg.name, msg.velocity, strict=False)
        )

    def health(self):
        """The statuses of the newest mobility/joint_health by name."""
        return {s.name: s for s in self.probe.messages(HEALTH)[-1].status}

    def drive_joints(self):
        return DRIVE_JOINTS
