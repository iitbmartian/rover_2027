"""The arm mode: serves the switch, announces the mode in use and the modes on offer.

Run with `ros2 launch rover_arm_control arm_nodes.launch.py`; values are in configs/arm/modes.yaml.
Both topics are latched, so a node that starts later still learns them. The mode moves nothing,
so this node does not follow the e-stop.
"""

from rclpy.node import Node
from rover_msgs.msg import ArmModes
from rover_msgs.srv import SetArmMode
from rover_node_kit.node.parameters import RequiredSettings
from rover_node_kit.node.qos import LATCHED
from rover_node_kit.node.runner import NodeProcess
from std_msgs.msg import String

from rover_arm_control.mode.arm_mode_switch import ArmModeSwitch
from rover_arm_control.settings import NODE_FILES


class ArmModeNode(Node):
    """Owns the arm mode. A start mode that is not on offer stops the start.

    Example:
        node = ArmModeNode(cli_args=PackageFiles().cli_args("arm_mode"))
    """

    def __init__(self, **node_kwargs):
        super().__init__("arm_mode", **node_kwargs)
        read = RequiredSettings(self, f"configs/{NODE_FILES['arm_mode'][0]}").read
        self.switch = ArmModeSwitch(list(read("modes")), read("start_mode"))
        self.mode_pub = self.create_publisher(String, "mode_in_use", LATCHED)
        self.modes_pub = self.create_publisher(ArmModes, "modes_on_offer", LATCHED)
        self.create_service(SetArmMode, "set_mode", self.on_set_mode)
        self.modes_pub.publish(ArmModes(modes=list(self.switch.modes)))
        self.mode_pub.publish(String(data=self.switch.mode))
        self.get_logger().info(f"arm mode up, mode={self.switch.mode}")

    def on_set_mode(self, request, response):
        """Serve set_mode: switch the mode and announce it, or answer why not."""
        answer = self.switch.request(request.mode)
        response.success, response.message = answer.success, answer.message
        if answer.changed:
            self.mode_pub.publish(String(data=self.switch.mode))
        if answer.success:
            self.get_logger().info(answer.message)
        else:
            self.get_logger().warn(answer.message)
        return response


def main():
    """ros2 run rover_arm_control arm_mode."""
    NodeProcess.run(ArmModeNode)
