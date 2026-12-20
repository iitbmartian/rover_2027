"""The topics between arm_joints and the ODrive boards of the arm."""

from functools import partial

from rover_msgs.msg import BoardHeartbeat, OdriveBoardCommand, OdriveBoardState
from rover_node_kit.node.qos import LATCHED

from rover_joints.arm.arm_parameters import JOINTS


class ArmLinks:
    """A command publisher, a state and a health subscription for each joint. A topic that cannot be
    made raises, and what was made before it is gone again.

    Example:
        links = ArmLinks(node, settings, on_state, on_health)   # called with (msg, joint=...)
        links.send("elbow", axis_command)
        links.close()
    """

    def __init__(self, node, settings, on_state, on_health):
        self._node = node
        self._commands, self._heard = {}, []
        try:
            for joint in JOINTS:
                command, state, health = (
                    settings.topic(key, joint) for key in ("command", "state", "health")
                )
                self._commands[joint] = node.create_publisher(OdriveBoardCommand, command, 1)
                self._heard.append(
                    node.create_subscription(
                        OdriveBoardState, state, partial(on_state, joint=joint), 5
                    )
                )
                self._heard.append(
                    node.create_subscription(
                        BoardHeartbeat, health, partial(on_health, joint=joint), LATCHED
                    )
                )
        except Exception:
            self.close()
            raise

    @staticmethod
    def message(command):
        """The OdriveBoardCommand of an AxisCommand, without a stamp."""
        msg = OdriveBoardCommand(
            requested_state=command.requested_state,
            control_mode=command.control_mode,
            input_mode=command.input_mode,
            input_velocity=float(command.input_velocity),
            input_position=float(command.input_position),
            velocity_feedforward=float(command.velocity_feedforward),
            clear_errors=command.clear_errors,
        )
        if command.gains is not None:
            for name, value in vars(command.gains).items():
                setattr(msg, name, value)
        return msg

    def send(self, joint, command):
        """Publish an AxisCommand for the axis of a joint."""
        msg = self.message(command)
        msg.header.stamp = self._node.get_clock().now().to_msg()
        self._commands[joint].publish(msg)

    def close(self):
        """Take every topic down."""
        for publisher in self._commands.values():
            self._node.destroy_publisher(publisher)
        for subscription in self._heard:
            self._node.destroy_subscription(subscription)
        self._commands, self._heard = {}, []
