"""Hold FLS_joint, the suspension's one free coordinate, near its rest pose.

Used when suspension is mimic, Bullet-Featherstone only. Then BLS, BRS and FRS are held by
<mimic> tags on the joints, enforced by the physics solver to the CAD ratios. Mimic constrains the
three followers relative to FLS, and nothing constrains FLS itself, so it needs this spring.

Until the rest pose is captured the same hold runs toward zero, because a free joint was measured
to crawl toward its limit under mimic: it reflects all four rockers' inertia through the constraint.
Zero is a safe provisional target because the measured rest position under the torque suspension
is -0.0007 deg. The maths is in suspension.py.

On shutdown the torque is left as it is.
"""

import math

import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from rover_gazebo.params import bind_live, require_positive
from rover_gazebo.suspension import RockerHolder

JOINT = "FLS_joint"


class RockerHoldNode(Node):
    def __init__(self):
        super().__init__("rocker_hold")
        # Stiffness and damping start from the four-joint coupling's tuning and are not yet tuned
        # for this single joint. The torque limit is higher because this joint carries all four
        # rockers' combined load.
        self.declare_parameter("stiffness", 8000.0)  # N m per rad of residual
        self.declare_parameter("damping", 1000.0)  # N m per rad/s of residual rate
        self.declare_parameter("max_torque", 2000.0)  # N m
        self.declare_parameter("update_rate", 400.0)  # Hz
        self.declare_parameter("capture_rest", True)
        self.declare_parameter("rest_capture_delay", 2.5)  # s after the first sample
        self.declare_parameter("max_torque_rate", 1.0e6)  # N m/s, effectively unlimited
        self.declare_parameter("velocity_filter_tau", 0.0)  # s, 0 disables the filter
        self.declare_parameter("pre_capture_hold", True)

        dt = 1.0 / require_positive(self, "update_rate")
        get = lambda name: self.get_parameter(name).value  # noqa: E731
        self.holder = RockerHolder(
            0.0,
            get("stiffness"),
            get("damping"),
            get("max_torque"),
            get("max_torque_rate"),
            get("velocity_filter_tau"),
            dt,
        )
        bind_live(self, self.holder, ["stiffness", "damping", "max_torque", "max_torque_rate"])
        self.add_on_set_parameters_callback(self._set_filter_tau)

        self.rest_known = False
        self.first_seen = None
        self.pos = None
        self.vel = None
        self.pub = self.create_publisher(
            Float64MultiArray, "rocker_coupling_controller/commands", 10
        )
        self.create_subscription(JointState, "joint_states", self.on_state, 10)
        self.create_timer(dt, self.step)
        self.create_timer(2.0, self.report)

    def _set_filter_tau(self, params):
        for p in params:
            if p.name == "velocity_filter_tau":
                self.holder.filter.tau = p.value
        return SetParametersResult(successful=True)

    def on_state(self, msg):
        if JOINT in msg.name:
            i = msg.name.index(JOINT)
            self.pos = msg.position[i] if i < len(msg.position) else math.nan
            self.vel = msg.velocity[i] if i < len(msg.velocity) else math.nan

    def step(self):
        if self.pos is None:
            return
        if not self.rest_known:
            if not self._rest_ready():
                return
        self._publish(self.holder.step(self.pos, self.vel))

    def _rest_ready(self):
        """Capture the rest pose after a delay. Hold toward zero while waiting. True once known."""
        if not self.get_parameter("capture_rest").value:
            self.holder.rest = 0.0
            self.rest_known = True
            return True
        now = self.get_clock().now()
        if self.first_seen is None:
            self.first_seen = now
            return False
        if (now - self.first_seen).nanoseconds * 1e-9 < self.get_parameter(
            "rest_capture_delay"
        ).value:
            if self.get_parameter("pre_capture_hold").value:
                self._publish(self.holder.pre_capture_step(self.pos, self.vel))
            return False
        if not math.isfinite(self.pos):
            return False  # never capture a bad sample as the rest pose
        self.holder.rest = self.pos
        self.get_logger().info(f"rest pose captured: {math.degrees(self.pos):+.3f} deg")
        self.rest_known = True
        return True

    def _publish(self, torque):
        self.pub.publish(Float64MultiArray(data=[torque]))

    def report(self):
        if not self.rest_known:
            self.get_logger().warn(f"waiting for {JOINT} on /joint_states")
            return
        self.get_logger().debug(f"residual deg: {math.degrees(self.holder.residual):.3f}")


def main():
    rclpy.init()
    node = RockerHoldNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
