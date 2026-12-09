"""Stand-in for what Nav2 needs from the rest of the rover: the transforms."""

from geometry_msgs.msg import TransformStamped
from rover_node_kit.node.qos import LATCHED
from tf2_msgs.msg import TFMessage


def send_transforms(node, base_frame):
    """Publish a latched map -> odom -> base frame from node."""
    transforms = []
    for parent, child in (("map", "odom"), ("odom", base_frame)):
        transform = TransformStamped()
        transform.header.frame_id = parent
        transform.child_frame_id = child
        transform.transform.rotation.w = 1.0
        transforms.append(transform)
    node.create_publisher(TFMessage, "/tf_static", LATCHED).publish(
        TFMessage(transforms=transforms)
    )
