"""QoS shared by every node that sends or reads the steering mode."""

from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy

# rover/steer_mode is published only on change, so it is latched. A subscriber that finishes
# discovery after the last change would otherwise never see it and silently stay on its default.
MODE_QOS = QoSProfile(
    depth=1,
    reliability=QoSReliabilityPolicy.RELIABLE,
    durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
)
