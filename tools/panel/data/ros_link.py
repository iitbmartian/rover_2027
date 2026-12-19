"""The subscriptions of the panel, on the node RosSide runs. The only file here with rclpy."""

from geometry_msgs.msg import TwistStamped
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from rover_msgs.msg import BatteryReadings, CanHealth, WheelFeedback
from rover_node_kit.node.qos import LATCHED
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from .readings import DRIVE_VALID, STEER_VALID

LIVE = QoSProfile(depth=5, reliability=QoSReliabilityPolicy.BEST_EFFORT)  # hears any publisher


class RosLink:
    """Turns the messages of the dashboard's topics into Readings. No decisions here.

    topics: the `topics` table of the dashboard's settings. buses: the CAN buses to watch.

    Example:
        RosLink(ros.node, readings, topics, ("can0", "can1"))
    """

    def __init__(self, node, readings, topics, buses):
        self._readings = readings
        node.create_subscription(BatteryReadings, topics["battery"], self._on_battery, LIVE)
        node.create_subscription(WheelFeedback, topics["wheel_feedback"], self._on_feedback, LIVE)
        node.create_subscription(JointState, "mobility/wheel_setpoints", self._on_setpoints, LIVE)
        node.create_subscription(TwistStamped, topics["cmd_vel"], self._on_command, LIVE)
        node.create_subscription(String, topics["steer_mode"], self._on_mode, LATCHED)
        for bus in buses:  # the dashboard names the drive bus; the others have the same form
            topic = topics["can_health"].replace("can0", bus)
            node.create_subscription(CanHealth, topic, self._on_bus(bus), LIVE)

    def _on_battery(self, msg):
        self._readings.battery(msg.voltage, msg.current, msg.soc)

    def _on_feedback(self, msg):
        both = STEER_VALID | DRIVE_VALID
        for module in msg.modules:
            valid = (module.flags & both) == both
            self._readings.wheel(module.wheel, module.steer_position, module.drive_velocity, valid)

    def _on_setpoints(self, msg):
        for index, name in enumerate(msg.name):
            wheel, _, kind = name.partition("_")
            if kind == "steer" and index < len(msg.position):
                self._readings.wheel_target(wheel, angle=msg.position[index])
            elif kind == "drive" and index < len(msg.velocity):
                self._readings.wheel_target(wheel, speed=msg.velocity[index])

    def _on_command(self, msg):
        twist = msg.twist
        self._readings.command(twist.linear.x, twist.linear.y, twist.angular.z)

    def _on_mode(self, msg):
        self._readings.mode(msg.data)

    def _on_bus(self, bus):
        def heard(msg):
            self._readings.bus(bus, msg.connected, msg.bus_state)

        return heard
