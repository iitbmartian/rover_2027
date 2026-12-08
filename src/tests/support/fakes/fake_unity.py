"""A stand-in for Unity: eight joints that follow what ROS sends, published as unity/joint_states.

setpoint mode  follows mobility/wheel_setpoints while mobility/controller_enable is true, and keeps
               its joints where they are while it is not (the effort of Unity's loops is zero)
effort mode    follows unity/effort_cmd: wheel speed lags the effort, steering turns at a rate
               proportional to it
"""

import time

from rclpy.node import Node
from rover_drive_adapter.joints.joint_names import DRIVE_JOINTS, JOINTS, STEER_JOINTS
from rover_drive_adapter.messages.joint_state_msg import JointStateMsg
from rover_node_kit.node.qos import LATCHED
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64MultiArray, String

RATE = 100.0
MAX_WHEEL_SPEED = 16.0  # rad/s at full effort
MAX_STEER_RATE = 2.0  # rad/s at full effort
LAG = 0.1  # s, of the wheel speed behind the effort or setpoint


class FakeUnity(Node):
    def __init__(self, mode="setpoint", publishing=True):
        super().__init__("fake_unity")
        self.mode, self.publishing = mode, publishing
        self.angle = dict.fromkeys(STEER_JOINTS, 0.0)
        self.speed = dict.fromkeys(DRIVE_JOINTS, 0.0)
        self.wheel_angle = dict.fromkeys(DRIVE_JOINTS, 0.0)
        self.setpoint = {}
        self.effort = dict.fromkeys(JOINTS, 0.0)
        self.enabled = False
        self.config = None
        self.last = time.monotonic()
        self.create_subscription(JointState, "mobility/wheel_setpoints", self.on_setpoints, 10)
        self.create_subscription(Bool, "mobility/controller_enable", self.on_enable, 10)
        self.create_subscription(String, "mobility/controller_config", self.on_config, LATCHED)
        self.create_subscription(Float64MultiArray, "unity/effort_cmd", self.on_effort, 10)
        self.pub = self.create_publisher(JointState, "unity/joint_states", 10)
        self.create_timer(1.0 / RATE, self.step)

    def on_setpoints(self, msg):
        for i, name in enumerate(msg.name):
            value = msg.position[i] if name in STEER_JOINTS else msg.velocity[i]
            self.setpoint[name] = value

    def on_enable(self, msg):
        self.enabled = msg.data

    def on_config(self, msg):
        self.config = msg.data

    def on_effort(self, msg):
        # steer fl fr bl br, then drive fl fr bl br
        self.effort = dict(zip(STEER_JOINTS + DRIVE_JOINTS, msg.data, strict=True))

    def drive_target(self, joint):
        if self.mode == "effort":
            return self.effort[joint] * MAX_WHEEL_SPEED
        return self.setpoint.get(joint, 0.0) if self.enabled else None

    def steer_rate(self, joint):
        if self.mode == "effort":
            return self.effort[joint] * MAX_STEER_RATE
        if not self.enabled:
            return 0.0
        return max(
            -MAX_STEER_RATE,
            min(MAX_STEER_RATE, 5.0 * (self.setpoint.get(joint, 0.0) - self.angle[joint])),
        )

    def step(self):
        now = time.monotonic()
        dt, self.last = min(now - self.last, 0.1), now
        rates = {}
        for joint in STEER_JOINTS:
            rates[joint] = self.steer_rate(joint)
            self.angle[joint] += rates[joint] * dt
        for joint in DRIVE_JOINTS:
            target = self.drive_target(joint)
            if target is not None:
                self.speed[joint] += (target - self.speed[joint]) * min(1.0, dt / LAG)
            self.wheel_angle[joint] += self.speed[joint] * dt
        if not self.publishing:
            return
        stamp = self.get_clock().now().to_msg()
        position = [self.angle[j] for j in STEER_JOINTS] + [
            self.wheel_angle[j] for j in DRIVE_JOINTS
        ]
        velocity = [rates[j] for j in STEER_JOINTS] + [self.speed[j] for j in DRIVE_JOINTS]
        self.pub.publish(JointStateMsg.make(stamp, JOINTS, position=position, velocity=velocity))


def main():
    import rclpy
    from rclpy.executors import ExternalShutdownException

    rclpy.init()
    node = FakeUnity()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
