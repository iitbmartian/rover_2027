"""IK mode, while IK is unmapped: warns the operator that the arm holds still.

Run with `ros2 launch rover_arm_control arm_nodes.launch.py`; it has no parameters. It publishes
nothing: arm_joint_control holds the arm still in every mode but joint.
"""

import time

from rclpy.node import Node
from rover_msgs.msg import ArmJog
from rover_node_kit.node.qos import LATCHED
from rover_node_kit.node.runner import NodeProcess
from std_msgs.msg import String

from rover_arm_control.joint.jog_intent import JogIntent

WARNING = "arm mode ik: IK is not mapped yet, the arm holds still"
WARNING_PERIOD = 5.0  # s, at most one warning this often


class ArmIkNode(Node):
    """Warns, at most every 5 s, while the mode is ik and a jog moves an axis.

    Example:
        node = ArmIkNode(cli_args=PackageFiles().cli_args("arm_ik"))
    """

    def __init__(self, **node_kwargs):
        super().__init__("arm_ik", **node_kwargs)
        self.mode = None  # the arm mode in use, None before arm/mode arrives
        self._warned = None  # monotonic s of the last warning
        self.create_subscription(String, "mode_in_use", self.on_mode, LATCHED)
        self.create_subscription(ArmJog, "jog", self.on_jog, 10)

    def on_mode(self, msg):
        """Follow the arm mode."""
        self.mode = msg.data

    def on_jog(self, msg):
        """Warn when the operator moves an axis in ik mode."""
        if self.mode != "ik" or not JogIntent.of(msg).deflected:
            return
        now = time.monotonic()
        if self._warned is None or now - self._warned >= WARNING_PERIOD:
            self._warned = now
            self.warn(WARNING)

    def warn(self, text):
        """Log a warning."""
        self.get_logger().warn(text)


def main():
    """ros2 run rover_arm_control arm_ik."""
    NodeProcess.run(ArmIkNode)
