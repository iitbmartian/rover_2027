#!/usr/bin/env python3
"""Differential wrist kinematics simulator node for MRT robotic arm.

Maps two input worm gear rotations (left, right) to wrist pitch and gripper roll:
  gw = 30.0 (single-start worm to 30-tooth worm wheel)
  gB = 33.0 / 27.0 (27-tooth side bevels to 33-tooth output bevel)

  pitch = (right + left) / (2 * gw)                   -> 30:1 overall
  roll  = (1 / gB) * (right - left) / (2 * gw)        -> 36.67:1 overall

Same direction & speed  -> wrist pitches.
Opposite direction      -> gripper rolls continuously (slip ring).
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration


class DifferentialWristNode(Node):
    def __init__(self):
        super().__init__("differential_wrist_node")
        self.declare_parameter("worm_reduction", 30.0)
        self.declare_parameter("bevel_ratio", 33.0 / 27.0)
        self.declare_parameter("publish_rate", 50.0)

        self.gw = float(self.get_parameter("worm_reduction").value)
        self.gB = float(self.get_parameter("bevel_ratio").value)
        rate = float(self.get_parameter("publish_rate").value)

        self.left_pos = 0.0
        self.right_pos = 0.0
        self.left_vel = 0.0
        self.right_vel = 0.0
        self.vel_mode = False
        self.last_time = self.get_clock().now()

        self.traj_pub = self.create_publisher(
            JointTrajectory, "/wrist_controller/joint_trajectory", 10
        )
        self.create_subscription(
            Float64MultiArray, "/wrist_worm_commands", self._pos_cb, 10
        )
        self.create_subscription(
            Float64MultiArray, "/wrist_worm_velocities", self._vel_cb, 10
        )
        self.timer = self.create_timer(1.0 / rate, self._on_timer)

        self.get_logger().info(
            f"DifferentialWristNode started (gw={self.gw}, gB={self.gB:.4f}). "
            "Publish [left, right] to /wrist_worm_commands (rad) or /wrist_worm_velocities (rad/s)."
        )

    def _pos_cb(self, msg: Float64MultiArray):
        if len(msg.data) >= 2:
            self.left_pos = float(msg.data[0])
            self.right_pos = float(msg.data[1])
            self.vel_mode = False

    def _vel_cb(self, msg: Float64MultiArray):
        if len(msg.data) >= 2:
            self.left_vel = float(msg.data[0])
            self.right_vel = float(msg.data[1])
            self.vel_mode = True

    def _on_timer(self):
        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds * 1e-9
        self.last_time = now

        if self.vel_mode and dt > 0.0:
            self.left_pos += self.left_vel * dt
            self.right_pos += self.right_vel * dt

        pitch = (self.right_pos + self.left_pos) / (2.0 * self.gw)
        roll = (1.0 / self.gB) * (self.right_pos - self.left_pos) / (2.0 * self.gw)

        # Clamp pitch to URDF joint limits; roll is continuous via slip ring
        pitch = max(-1.5708, min(1.5708, pitch))

        traj = JointTrajectory()
        traj.joint_names = [
            "wrist_left_worm_joint",
            "wrist_right_worm_joint",
            "wrist_pitch_joint",
            "wrist_roll_joint",
        ]
        pt = JointTrajectoryPoint()
        pt.positions = [self.left_pos, self.right_pos, pitch, roll]
        pt.time_from_start = Duration(sec=0, nanosec=50_000_000)
        traj.points.append(pt)
        self.traj_pub.publish(traj)


def main(args=None):
    rclpy.init(args=args)
    node = DifferentialWristNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
