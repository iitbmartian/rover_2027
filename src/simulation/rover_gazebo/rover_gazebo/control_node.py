"""Explicit PID mode: track the steering angle and wheel speed targets with joint torques.

The law is in explicit_pid.py. The joint state and odometry subscriptions and the timer exist only
while the mode is active: running them idle costs most of a processor core.
"""

import math
from dataclasses import fields

import yaml
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rover_kinematics.geometry import STATIONS
from rover_ros_utils.qos import LATCHED
from rover_ros_utils.runner import run_node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String

from rover_gazebo.explicit_pid import STEER_JOINTS, WHEEL_JOINTS, ExplicitPid, Gains
from rover_gazebo.geometry_file import default_path


class ExplicitPidControlNode(Node):
    def __init__(self):
        super().__init__("explicit_pid_control")
        self.declare_parameter("kinematics_file", default_path())
        for field in fields(Gains):
            self.declare_parameter(field.name, field.default)
        self.declare_parameter("update_rate", 200.0)  # Hz

        with open(self.get_parameter("kinematics_file").value) as f:
            wheels = yaml.safe_load(f)["rover"]["wheels"]
        self.control = ExplicitPid(
            tuple(wheels[s]["steer_sign"] for s in STATIONS),
            tuple(wheels[s]["drive_sign"] for s in STATIONS),
        )
        self.mode = "ackermann"
        self.pos, self.vel = {}, {}
        self.steer_target = self.wheel_target = None
        self.yaw_rate = 0.0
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
        self.create_subscription(String, "rover/steer_mode", self.on_mode, LATCHED)
        self.dt = 1.0 / self.get_parameter("update_rate").value

    def on_mode(self, msg):
        name = msg.data.strip().lower()
        if name == "explicit_pid" and self.mode != "explicit_pid":
            self.enter()
        elif name != "explicit_pid" and self.mode == "explicit_pid":
            self.leave()
        self.mode = name

    def enter(self):
        self.control.reset()
        self.pos, self.vel = {}, {}
        self.steer_target = self.wheel_target = None
        self.yaw_rate = 0.0
        self.joint_state_sub = self.create_subscription(
            JointState, "joint_states", self.on_state, 10
        )
        self.odom_sub = self.create_subscription(Odometry, "odom", self.on_odom, 10)
        self.step_timer = self.create_timer(self.dt, self.step)

    def leave(self):
        self.destroy_subscription(self.joint_state_sub)
        self.destroy_subscription(self.odom_sub)
        self.step_timer.cancel()
        self.destroy_timer(self.step_timer)
        self.joint_state_sub = self.odom_sub = self.step_timer = None

    def on_state(self, msg):
        for i, name in enumerate(msg.name):
            if name in STEER_JOINTS or name in WHEEL_JOINTS:
                self.pos[name] = msg.position[i] if i < len(msg.position) else 0.0
                self.vel[name] = msg.velocity[i] if i < len(msg.velocity) else 0.0

    def on_odom(self, msg):
        # under some physics engines most odometry samples carry NaN, which would resolve the
        # torque clamp to full effort on all four steering joints
        z = msg.twist.twist.angular.z
        self.yaw_rate = 0.0 if math.isnan(z) else z

    def checked(self, msg, joints, name):
        if len(msg.data) == len(joints):
            return list(msg.data)
        self.get_logger().warn(f"{name} has {len(msg.data)} values, want {len(joints)}, ignored")
        return None

    def on_steer_target(self, msg):
        self.steer_target = self.checked(msg, STEER_JOINTS, "steer_target") or self.steer_target

    def on_wheel_target(self, msg):
        self.wheel_target = self.checked(msg, WHEEL_JOINTS, "wheel_target") or self.wheel_target

    def step(self):
        if self.mode != "explicit_pid" or self.steer_target is None or self.wheel_target is None:
            return
        if not all(j in self.pos for j in STEER_JOINTS + WHEEL_JOINTS):
            return
        gains = Gains(**{f.name: self.get_parameter(f.name).value for f in fields(Gains)})
        steer = self.control.steer(
            self.steer_target, self.pos, self.vel, self.yaw_rate, gains, self.dt
        )
        wheels = self.control.wheels(self.wheel_target, self.vel, gains, self.dt)
        self.steer_pub.publish(Float64MultiArray(data=steer))
        self.wheel_pub.publish(Float64MultiArray(data=wheels))


def main():
    run_node(ExplicitPidControlNode)
