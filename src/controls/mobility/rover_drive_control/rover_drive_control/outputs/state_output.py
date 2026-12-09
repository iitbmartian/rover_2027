"""What the drive is doing and why, as rover_msgs/DriveState."""

from rover_msgs.msg import DriveState
from rover_node_kit.node.qos import LATCHED


class StateOutput:
    """Publishes the drive state latched, so a late reader gets the latest one.

    The reason holds why the drive is not running, then the wheels with old feedback.

    Example:
        StateOutput(node).send(machine, estop=False, steer_mode="crab", stale=StaleFeedback())
    """

    def __init__(self, node):
        self._clock = node.get_clock()
        self.publisher = node.create_publisher(DriveState, "drive_state", LATCHED)

    def send(self, machine, estop, steer_mode, stale):
        """machine: the DriveStateMachine, its state name is the constant in lower case.
        stale: the StaleFeedback of the wheels."""
        reason = "; ".join(part for part in (machine.reason, stale.text()) if part)
        msg = DriveState(
            state=getattr(DriveState, machine.state.upper()),
            estop=bool(estop),
            steer_mode=steer_mode,
            reason=reason,
        )
        msg.header.stamp = self._clock.now().to_msg()
        self.publisher.publish(msg)
