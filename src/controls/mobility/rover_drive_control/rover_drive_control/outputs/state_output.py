"""What the drive is doing and why, as rover_msgs/DriveStatus."""

from rover_msgs.msg import DriveStatus
from rover_node_kit.node.qos import LATCHED


class StateOutput:
    """Publishes the drive state latched, so a late reader gets the latest one.

    The reason holds why the drive is not running, then the wheels with old feedback.

    Example:
        StateOutput(node).send(machine, brake=False, steer_mode="crab", stale=StaleFeedback())
    """

    def __init__(self, node):
        self._clock = node.get_clock()
        self.publisher = node.create_publisher(DriveStatus, "drive_state", LATCHED)

    def send(self, machine, brake, steer_mode, stale):
        """machine: the DriveStateMachine, whose state in capitals is the message constant.
        stale: the StaleFeedback of the wheels."""
        reason = "; ".join(part for part in (machine.reason, stale.text()) if part)
        msg = DriveStatus(
            state=getattr(DriveStatus, machine.state.upper()),
            brake=bool(brake),
            steer_mode=steer_mode,
            reason=reason,
        )
        msg.header.stamp = self._clock.now().to_msg()
        self.publisher.publish(msg)
