"""Hold the rocker suspension on its kinematic constraints using joint torques.

Used when suspension is torque, the default, on every physics engine except Bullet-Featherstone.
Gazebo has no solver-level way to enforce these constraints there, so this is the only mechanism.
The torque maths is in suspension.py. This node reads joint states, captures the rest pose once
the rover has settled, and publishes the torques.

Rest capture matters: a small residual survives from the moment the rover settles onto the ground,
because the wheels hold still, and a pure CAD-pose reference would push against it forever.
Capturing the pose once settled zeroes that standing push, and leaves the coupling to resist
changes.

On shutdown the torques are left as they are. Zero torque would let the suspension fold.
"""

import math
import os

import rclpy
from ament_index_python.packages import get_package_share_directory
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from rover_gazebo.geometry import ROCKER_ORDER, load_geometry
from rover_gazebo.params import bind_live, require_positive
from rover_gazebo.suspension import RockerCoupler


class RockerCouplingNode(Node):
    def __init__(self):
        super().__init__("rocker_coupling")
        share = get_package_share_directory("rover_description")
        self.declare_parameter(
            "kinematics_file", os.path.join(share, "config", "rover_kinematics.yaml")
        )
        # Stiff enough that a rocker carrying a quarter of a 107 kg rover on a 0.22 m arm, about
        # 58 N m, deflects well under a degree.
        self.declare_parameter("stiffness", 8000.0)  # N m per rad of residual
        self.declare_parameter("damping", 1000.0)  # N m per rad/s of residual rate
        self.declare_parameter("max_torque", 400.0)  # N m, per joint
        self.declare_parameter("update_rate", 400.0)  # Hz
        self.declare_parameter("capture_rest", True)
        self.declare_parameter("rest_capture_delay", 2.5)  # s after the first sample
        self.declare_parameter("max_torque_rate", 1.0e6)  # N m/s, effectively unlimited
        self.declare_parameter("velocity_filter_tau", 0.0)  # s, 0 disables the filter

        geometry = load_geometry(self.get_parameter("kinematics_file").value)
        for a, b, ratio in geometry.constraints:
            self.get_logger().info(f"constraint  {a} = {ratio:+.6f} x {b}")
        dt = 1.0 / require_positive(self, "update_rate")
        get = lambda name: self.get_parameter(name).value  # noqa: E731
        self.coupler = RockerCoupler(
            ROCKER_ORDER,
            geometry.constraints,
            [0.0] * len(geometry.constraints),
            get("stiffness"),
            get("damping"),
            get("max_torque"),
            get("max_torque_rate"),
            get("velocity_filter_tau"),
            dt,
        )
        bind_live(self, self.coupler, ["stiffness", "damping", "max_torque", "max_torque_rate"])
        self.add_on_set_parameters_callback(self._set_filter_tau)

        self.rest_known = False
        self.first_seen = None
        self.pos = {}
        self.vel = {}
        self.pub = self.create_publisher(
            Float64MultiArray, "rocker_coupling_controller/commands", 10
        )
        self.create_subscription(JointState, "joint_states", self.on_state, 10)
        self.create_timer(dt, self.step)
        self.create_timer(2.0, self.report)

    def _set_filter_tau(self, params):
        for p in params:
            if p.name == "velocity_filter_tau":
                for f in self.coupler.filters.values():
                    f.tau = p.value
        return SetParametersResult(successful=True)

    def on_state(self, msg):
        for i, name in enumerate(msg.name):
            if name in ROCKER_ORDER:
                # a missing entry is stored as NaN, which the coupler ignores
                self.pos[name] = msg.position[i] if i < len(msg.position) else math.nan
                self.vel[name] = msg.velocity[i] if i < len(msg.velocity) else math.nan

    def step(self):
        if not all(j in self.pos for j in ROCKER_ORDER):
            return
        if not self.rest_known and not self._capture_rest():
            return
        torque = self.coupler.step(self.pos, self.vel)
        self.pub.publish(Float64MultiArray(data=[torque[j] for j in ROCKER_ORDER]))

    def _capture_rest(self):
        """Capture the rest pose after a delay. Returns True once it is known."""
        if self.get_parameter("capture_rest").value:
            now = self.get_clock().now()
            if self.first_seen is None:
                self.first_seen = now
                return False
            if (now - self.first_seen).nanoseconds * 1e-9 < self.get_parameter(
                "rest_capture_delay"
            ).value:
                return False
            if not all(math.isfinite(self.pos[j]) for j in ROCKER_ORDER):
                return False  # never capture a bad sample as the rest pose
            self.coupler.rest = self.coupler.residuals_at(self.pos)
            self.get_logger().info(
                "rest pose captured: "
                + ", ".join(f"{math.degrees(v):+.3f} deg" for v in self.coupler.rest)
            )
        self.rest_known = True
        return True

    def report(self):
        if not self.rest_known:
            self.get_logger().warn("waiting for rocker joints on /joint_states")
            return
        deg = [math.degrees(e) for e in self.coupler.residuals]
        self.get_logger().debug(
            "residuals deg: left %.3f  right %.3f  differential %.3f" % tuple(deg)
        )


def main():
    rclpy.init()
    node = RockerCouplingNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
