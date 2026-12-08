"""What the drive is doing and why, as rover_msgs/DriveState."""

from rover_msgs.msg import DriveState
from rover_node_kit.node.qos import LATCHED


class StateOutput:
    """Publishes the drive state latched, so a late reader gets the latest one.

    Example:
        StateOutput(node).send(machine, armed=True, estop=False, steer_mode="crab")
    """

    def __init__(self, node):
        self._clock = node.get_clock()
        self.publisher = node.create_publisher(DriveState, "drive_state", LATCHED)

    def send(self, machine, armed, estop, steer_mode):
        """machine: the DriveStateMachine; its state name is the constant in lower case."""
        msg = DriveState(
            state=getattr(DriveState, machine.state.upper()),
            armed=bool(armed),
            estop=bool(estop),
            steer_mode=steer_mode,
            reason=machine.reason,
        )
        msg.header.stamp = self._clock.now().to_msg()
        self.publisher.publish(msg)
