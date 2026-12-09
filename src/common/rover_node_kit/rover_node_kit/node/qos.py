"""QoS profiles that publishers and subscribers of one topic must share."""

from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy

# For a state published only when it changes, such as mobility/steer_mode. Without transient local a
# subscriber that starts after the last change never learns it and stays on its default.
LATCHED = QoSProfile(
    depth=1,
    reliability=QoSReliabilityPolicy.RELIABLE,
    durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
)

# State like topics are published LATCHED. This reads them from any publisher, latched or not,
# such as `ros2 topic pub`.
STATE_SUB = QoSProfile(
    depth=1, reliability=QoSReliabilityPolicy.RELIABLE, durability=QoSDurabilityPolicy.VOLATILE
)
