"""joint_states for the robot model, from the drive's joints and the suspension.

The one publisher of joint_states. rover_bringup mobility.launch.py starts it on every target,
mobility_nodes.launch.py with model:=true. The values:
configs/mobility/nodes/model.yaml.
"""

from rclpy.node import Node
from rover_drive_joints.messages.joint_state_msg import JointStateMsg
from rover_drive_kinematics.geometry.geometry_loader import GeometryLoader
from rover_node_kit.node.parameters import RequiredSettings
from rover_node_kit.node.runner import NodeProcess
from sensor_msgs.msg import JointState

from rover_drive_control.model.model_joint_map import ModelJointMap
from rover_drive_control.settings import PackageFiles


class ModelJointsNode(Node):
    """Publishes every moving joint of the model once per drive joint state.

    Example:
        node = ModelJointsNode(cli_args=PackageFiles().cli_args("model_joints"))
    """

    def __init__(self, **node_kwargs):
        super().__init__("model_joints", **node_kwargs)
        read = RequiredSettings(self, PackageFiles.source(self.get_name())).read
        names, rest = list(read("suspension_joints")), list(read("suspension_rest"))
        if len(names) != len(rest):
            raise ValueError("parameter suspension_rest needs one angle per suspension joint")
        path = read("kinematics_file") or GeometryLoader.default_path()
        self.joints = ModelJointMap(GeometryLoader.load(path), dict(zip(names, rest, strict=True)))
        self.pub = self.create_publisher(JointState, "model_joint_states", 10)
        self.create_subscription(JointState, "wheel_joint_states", self.on_wheels, 10)
        self.create_subscription(JointState, "suspension_states", self.on_suspension, 10)

    def on_wheels(self, msg):
        """Take the drive's joints and publish the whole model."""
        position, velocity, _ = JointStateMsg.to_dicts(msg)
        self.joints.take_wheels(position, velocity)
        names, positions, velocities = self.joints.state()
        self.pub.publish(
            JointStateMsg.make(msg.header.stamp, names, position=positions, velocity=velocities)
        )

    def on_suspension(self, msg):
        """Take measured suspension angles."""
        position, velocity, _ = JointStateMsg.to_dicts(msg)
        self.joints.take_suspension(position, velocity)


def main():
    """ros2 run rover_drive_control model_joints."""
    NodeProcess.run(ModelJointsNode)
