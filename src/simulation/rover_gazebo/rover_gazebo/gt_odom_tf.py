"""Publish the simulator's ground truth odometry as the transform odom -> base_footprint.

A debugging aid: with a perfect pose, a wrong map is the mapping's fault and not the odometry's.
"""

import math

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rover_node_kit.node.runner import NodeProcess
from tf2_ros import TransformBroadcaster

FRAMES = ("odom_frame_id", "base_frame_id")


def transform_from_odom(msg, odom_frame, base_frame):
    """The transform for an odometry message, or None when its pose is not finite.

    The configured frame names are used, not the message's, which come from the Gazebo plugin and
    may not match the URDF.
    """
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    if not all(map(math.isfinite, (p.x, p.y, p.z, q.x, q.y, q.z, q.w))):
        return None
    t = TransformStamped()
    t.header.stamp = msg.header.stamp
    t.header.frame_id = odom_frame
    t.child_frame_id = base_frame
    t.transform.translation.x = p.x
    t.transform.translation.y = p.y
    t.transform.translation.z = p.z
    t.transform.rotation = q
    return t


class GtOdomTfNode(Node):
    def __init__(self):
        super().__init__("gt_odom_tf")
        read_only = ParameterDescriptor(read_only=True)
        self.declare_parameter("odom_frame_id", "odom", read_only)
        self.declare_parameter("base_frame_id", "base_footprint", read_only)
        self.frames = [self.get_parameter(name).value for name in FRAMES]
        self.tf = TransformBroadcaster(self)
        # reliable, as ros_gz_bridge publishes
        self.create_subscription(Odometry, "odom", self.on_odom, 10)
        self.get_logger().info("republishing odom as {} -> {}".format(*self.frames))

    def on_odom(self, msg):
        transform = transform_from_odom(msg, *self.frames)
        if transform is None:
            self.get_logger().warn("pose is not finite, dropped", throttle_duration_sec=2.0)
            return
        self.tf.sendTransform(transform)


def main():
    NodeProcess.run(GtOdomTfNode)
