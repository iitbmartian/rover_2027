"""The feedback half of the drive adapter: measurements in, mobility/joint_states out.

a target's measurements  -->  mobility/joint_states
"""

from rclpy.node import Node
from rover_drive_joints.joint_names import JOINTS
from rover_drive_joints.messages.joint_state_msg import JointStateMsg
from rover_node_kit.node.parameters import OVERRIDABLE, NodeParameters, RequiredSettings
from rover_node_kit.node.topic_names import JOINT_STATES
from rover_node_kit.safety.freshness import Freshness
from rover_node_kit.values.rover_values import RoverValues
from sensor_msgs.msg import JointState


class FeedbackNode(Node):
    """Subclasses fill the feedback state, then call publish_feedback.

    pos, vel     steering angle, and every joint's rate
    drive_pos    accumulated wheel angle of the drive joints
    src_time     when each joint last had a source sample

    Example:
        node = FeedbackNode("sensor", parameter_overrides=settings)
        node.pos["fl_steer"], node.vel["fl_drive"] = 0.1, 2.0
        node.src_time["fl_steer"] = node.src_time["fl_drive"] = node.get_clock().now()
        node.create_timer(1.0 / node.rate, node.publish_feedback)
    """

    # where a missing value belongs, a target names its own file
    SETTINGS_FILE = "the settings file of this target"

    def __init__(self, name, **node_kwargs):
        super().__init__(name, **OVERRIDABLE, **node_kwargs)
        limits = RoverValues.plausible_limits()  # rover_description/config/rover_motors.yaml
        self.max_angle, self.max_speed = limits["max_joint_angle"], limits["max_joint_speed"]
        required = RequiredSettings(self, self.SETTINGS_FILE).read
        self.rate = float(required("update_rate"))
        # a joint silent this long is not published, so the controller stops instead of
        # being fed a frozen value
        self.source_timeout = float(required("source_timeout"))
        NodeParameters.guard(
            self,
            ["update_rate", "source_timeout"],
            positive=("update_rate", "source_timeout"),
            fixed=NodeParameters.at_start(self, ("update_rate", "source_timeout")),
        )
        self.pos, self.vel, self.drive_pos = {}, {}, {}
        self.src_time = {}
        self.new_joints = set()
        # publish only when the source sent something new, instead of at the adapter rate
        self.publish_on_new_data = bool(NodeParameters.read(self, "publish_on_new_data", False))
        self.new_data = False
        self._silent = set()
        self.joint_pub = self.create_publisher(JointState, JOINT_STATES, 10)

    def mark_new(self, joints):
        """These joints have a new measurement."""
        self.new_joints.update(joints)

    def is_live(self, joint, now):
        """Fed by ingest: it needs a recent sample. Computed by the adapter: always."""
        then = self.src_time.get(joint)
        if then is None or self.source_timeout <= 0.0:
            return True
        ok = Freshness.fresh(now, then, self.source_timeout)
        if not ok and joint not in self._silent:
            self.get_logger().warn(
                f"{joint}: no source data for {self.source_timeout:.2f} s, not publishing it"
            )
            self._silent.add(joint)
        elif ok and joint in self._silent:
            self.get_logger().info(f"{joint}: source data back")
            self._silent.discard(joint)
        return ok

    def publish_feedback(self):
        """Publish the joints that have a value and are live."""
        if self.publish_on_new_data and self.src_time:
            if not self.new_data:
                return
            self.new_data = False
        now = self.get_clock().now()
        names = [j for j in JOINTS if (j in self.pos or j in self.vel) and self.is_live(j, now)]
        if names:
            self._publish(now.to_msg(), names)

    def _publish(self, stamp, names):
        self.new_joints = set()
        self.joint_pub.publish(
            JointStateMsg.mirror(stamp, names, self.pos, self.drive_pos, self.vel)
        )
