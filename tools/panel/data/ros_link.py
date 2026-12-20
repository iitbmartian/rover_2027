"""The subscriptions of the panel, on the node RosSide runs. The only file here with rclpy."""

from geometry_msgs.msg import TwistStamped
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from rover_msgs.msg import (
    CanHealth,
    OdriveBoardState,
    PowerBoxStatus,
    Stm32BoardState,
    Stm32ServoBoardState,
)
from rover_node_kit.node.qos import LATCHED
from sensor_msgs.msg import JointState
from std_msgs.msg import String

ARM_STATES = {  # board: its message on hw/<board>/state
    "shoulder": OdriveBoardState,
    "elbow": OdriveBoardState,
    "base": Stm32BoardState,
    "wrist": Stm32BoardState,
    "gripper": Stm32ServoBoardState,
}
LIVE = QoSProfile(depth=5, reliability=QoSReliabilityPolicy.BEST_EFFORT)  # hears any publisher


class RosLink:
    """Turns the messages of the dashboard's topics into Readings. No decisions here.

    topics: the `topics` table of the dashboard's settings. buses: the CAN buses to watch.
    arm: ArmReadings.

    Example:
        RosLink(ros.node, readings, topics, ("can0", "can1"), arm)
    """

    def __init__(self, node, readings, topics, buses, arm):
        self._readings, self._arm = readings, arm
        node.create_subscription(PowerBoxStatus, topics["power_box"], self._on_power, LIVE)
        node.create_subscription(JointState, topics["joint_states"], self._on_feedback, LIVE)
        node.create_subscription(JointState, "mobility/wheel_setpoints", self._on_setpoints, LIVE)
        node.create_subscription(TwistStamped, topics["cmd_vel"], self._on_command, LIVE)
        node.create_subscription(String, topics["steer_mode"], self._on_mode, LATCHED)
        for board, kind in ARM_STATES.items():
            heard = self._on_axis if kind is OdriveBoardState else self._on_arm_board
            node.create_subscription(kind, f"hw/{board}/state", heard, LIVE)
        for name in ("arm_command", "arm_joint_command"):
            node.create_subscription(JointState, topics[name], self._on_arm_command, LIVE)
        for bus in buses:  # the dashboard names the drive bus; the others have the same form
            topic = topics["can_health"].replace("can0", bus)
            node.create_subscription(CanHealth, topic, self._on_bus(bus), LIVE)

    def _on_power(self, msg):
        self._readings.battery(msg.battery_voltage, msg.current)

    def _on_feedback(self, msg):
        """A wheel is valid when its steering angle and its drive speed are both in the message."""
        angle = {}
        speed = {}
        for index, name in enumerate(msg.name):
            wheel, _, kind = name.partition("_")
            if kind == "steer" and index < len(msg.position):
                angle[wheel] = msg.position[index]
            elif kind == "drive" and index < len(msg.velocity):
                speed[wheel] = msg.velocity[index]
        for wheel in angle.keys() | speed.keys():
            valid = wheel in angle and wheel in speed
            self._readings.wheel(wheel, angle.get(wheel, 0.0), speed.get(wheel, 0.0), valid)

    def _on_setpoints(self, msg):
        for index, name in enumerate(msg.name):
            wheel, _, kind = name.partition("_")
            if kind == "steer" and index < len(msg.position):
                self._readings.wheel_target(wheel, angle=msg.position[index])
            elif kind == "drive" and index < len(msg.velocity):
                self._readings.wheel_target(wheel, speed=msg.velocity[index])

    def _on_axis(self, msg):
        if msg.board in ARM_STATES:
            self._arm.axis(msg.board, msg.axis_state, msg.axis_error)

    def _on_arm_board(self, msg):
        if msg.board not in ARM_STATES:
            return
        motors = {"M1": msg.motor1, "M2": getattr(msg, "motor2", None)}
        self._arm.board(
            msg.board,
            {
                name: (m.encoder.count, m.encoder.range, m.current, m.limit1, m.limit2)
                for name, m in motors.items()
                if m is not None
            },
        )

    def _on_arm_command(self, msg):
        self._arm.command(dict(zip(msg.name, msg.velocity, strict=False)))

    def _on_command(self, msg):
        twist = msg.twist
        self._readings.command(twist.linear.x, twist.linear.y, twist.angular.z)

    def _on_mode(self, msg):
        self._readings.mode(msg.data)

    def _on_bus(self, bus):
        def heard(msg):
            self._readings.bus(bus, msg.connected, msg.bus_state)

        return heard
