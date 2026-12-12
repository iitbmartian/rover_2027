"""Topic names and QoS shared by the link nodes. Names are relative, remap to move them."""

from rclpy.qos import QoSProfile, ReliabilityPolicy

HEARTBEAT = "comms/heartbeat"
PROBE = "comms/probe"
PROBE_ECHO = "comms/probe_echo"
LINK_STATS = "comms/link_stats"

# only the newest beat matters
HEARTBEAT_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
# a lost probe must count as lost, not arrive late after a retransmission
PROBE_QOS = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
