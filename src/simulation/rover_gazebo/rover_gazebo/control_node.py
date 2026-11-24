"""Independently PID-control the 8 explicit-drive joints, one loop per joint.

This is explicit_pid mode's counterpart to explicit mode's ideal group controllers. The same
movement: A and D sweep a shared aim, W and S roll the wheels along it. But each of the 4 steering
joints and 4 wheel joints is closed over its own torque loop here, so nothing assumes the
four joints of a group move alike. The maths is in explicit_pid.py and pid.py.

rover_kinematics_node owns the driving logic and only publishes targets. This node does nothing
until explicit_pid is the mode, and its joint-state and odometry subscriptions and its timer exist
only then, because a subscription and a 200 Hz timer are themselves a measurable cost.

On shutdown the torques are left as they are.
"""

import os

import rclpy
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String

from rover_gazebo.explicit_pid import ExplicitPidController, PidGains
from rover_gazebo.geometry import STEER_JOINTS, WHEEL_JOINTS, load_geometry
from rover_gazebo.params import bind_live, declare_from, read_into, require_positive
from rover_gazebo.qos import MODE_QOS


class ExplicitPidControlNode(Node):
    def __init__(self):
        super().__init__("explicit_pid_control")
        share = get_package_share_directory("rover_description")
        self.declare_parameter(
            "kinematics_file", os.path.join(share, "config", "rover_kinematics.yaml")
        )
        self.declare_parameter("update_rate", 200.0)  # Hz
        declare_from(self, PidGains())

        geometry = load_geometry(self.get_parameter("kinematics_file").value)
        self.dt = 1.0 / require_positive(self, "update_rate")
        self.controller = ExplicitPidController(
            [s.steer_sign for s in geometry.stations],
            [s.drive_sign for s in geometry.stations],
            read_into(self, PidGains()),
            self.dt,
        )
        bind_live(self, self.controller.gains)

        self.mode = "ackermann"  # the kinematics node's own default
        self.pos = {}
        self.vel = {}
        self.steer_target = None  # rad, FL, FR, BL, BR
        self.wheel_target = None  # rad/s
        self.chassis_yaw_rate = 0.0
        self.joint_state_sub = self.odom_sub = self.step_timer = None

        self.steer_pub = self.create_publisher(
            Float64MultiArray, "steer_pid_controller/commands", 10
        )
        self.wheel_pub = self.create_publisher(
            Float64MultiArray, "wheel_pid_controller/commands", 10
        )
        self.create_subscription(
            Float64MultiArray, "explicit_pid_control/steer_target", self.on_steer_target, 10
        )
        self.create_subscription(
            Float64MultiArray, "explicit_pid_control/wheel_target", self.on_wheel_target, 10
        )
        self.create_subscription(String, "rover/steer_mode", self.on_mode, MODE_QOS)

    def on_mode(self, msg):
        name = msg.data.strip().lower()
        entering = name == "explicit_pid" and self.mode != "explicit_pid"
        leaving = name != "explicit_pid" and self.mode == "explicit_pid"
        if entering:
            self.controller.reset()
            self.pos, self.vel = {}, {}
            self.steer_target = self.wheel_target = None
            self.chassis_yaw_rate = 0.0
            self.joint_state_sub = self.create_subscription(
                JointState, "joint_states", self.on_state, 10
            )
            self.odom_sub = self.create_subscription(Odometry, "odom", self.on_odom, 10)
            self.step_timer = self.create_timer(self.dt, self.step)
        elif leaving:
            self.destroy_subscription(self.joint_state_sub)
            self.destroy_subscription(self.odom_sub)
            self.step_timer.cancel()
            self.destroy_timer(self.step_timer)
            self.joint_state_sub = self.odom_sub = self.step_timer = None
        self.mode = name

    def on_state(self, msg):
        nan = float("nan")
        for i, name in enumerate(msg.name):
            if name in STEER_JOINTS or name in WHEEL_JOINTS:
                self.pos[name] = msg.position[i] if i < len(msg.position) else nan
                self.vel[name] = msg.velocity[i] if i < len(msg.velocity) else nan

    def on_odom(self, msg):
        # A NaN here is passed on and zeroed by the controller. The Bullet-Featherstone engine
        # was measured reporting NaN yaw rate on about 97 percent of messages.
        self.chassis_yaw_rate = msg.twist.twist.angular.z

    def on_steer_target(self, msg):
        self.steer_target = self._four(msg, "steer_target", self.steer_target)

    def on_wheel_target(self, msg):
        self.wheel_target = self._four(msg, "wheel_target", self.wheel_target)

    def _four(self, msg, what, old):
        if len(msg.data) == 4:
            return list(msg.data)
        self.get_logger().warn(f"{what} has {len(msg.data)} values, want 4, ignored")
        return old

    def step(self):
        if self.mode != "explicit_pid" or self.steer_target is None or self.wheel_target is None:
            return
        if not all(j in self.pos for j in STEER_JOINTS + WHEEL_JOINTS):
            return  # no joint states yet
        steer, wheel = self.controller.step(
            self.steer_target,
            self.wheel_target,
            [self.pos[j] for j in STEER_JOINTS],
            [self.vel[j] for j in STEER_JOINTS],
            [self.vel[j] for j in WHEEL_JOINTS],
            self.chassis_yaw_rate,
        )
        self.steer_pub.publish(Float64MultiArray(data=steer))
        self.wheel_pub.publish(Float64MultiArray(data=wheel))


def main():
    rclpy.init()
    node = ExplicitPidControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
