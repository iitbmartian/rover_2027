"""Hold the rocker suspension with joint torques, by the law in suspension.py."""

import math

from rclpy.node import Node
from rover_kinematics.geometry import load_geometry
from rover_ros_utils.params import guard_parameters
from rover_ros_utils.runner import run_node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from rover_gazebo.geometry_file import default_path
from rover_gazebo.joint_sample import read_joints
from rover_gazebo.suspension import JOINTS, RockerCoupler, load_constraints

GAINS = ("stiffness", "damping", "max_torque", "max_torque_rate", "velocity_filter_tau")


class RockerCouplingNode(Node):
    def __init__(self):
        super().__init__("rocker_coupling")
        self.declare_parameter("kinematics_file", default_path())
        # a rocker carrying a quarter of a 107 kg rover on a 0.22 m arm, about 58 N m, must
        # deflect well under a degree
        self.declare_parameter("stiffness", 8000.0)  # N m per rad of residual
        self.declare_parameter("damping", 1000.0)  # N m per rad/s of residual rate
        self.declare_parameter("max_torque", 400.0)  # N m, per joint
        self.declare_parameter("update_rate", 400.0)  # Hz
        self.declare_parameter("capture_rest", True)
        self.declare_parameter("rest_capture_delay", 2.5)  # s after the first sample
        self.declare_parameter("max_torque_rate", 1.0e6)  # N m/s, effectively unlimited
        self.declare_parameter("velocity_filter_tau", 0.0)  # s, 0 disables the filter

        guard_parameters(
            self,
            [*GAINS, "update_rate", "rest_capture_delay"],
            positive=("update_rate",),
            fixed=("update_rate",),
        )
        geometry = load_geometry(self.get_parameter("kinematics_file").value)
        constraints = load_constraints(geometry.coupling)
        for a, b, ratio in constraints:
            self.get_logger().info(f"constraint  {a} = {ratio:+.6f} x {b}")
        self.coupler = RockerCoupler(constraints)
        self.first_seen = None
        self.pos = {}
        self.vel = {}
        self.bad_sample = False

        self.pub = self.create_publisher(
            Float64MultiArray, "rocker_coupling_controller/commands", 10
        )
        self.create_subscription(JointState, "joint_states", self.on_state, 10)
        self.create_timer(1.0 / self.get_parameter("update_rate").value, self.step)
        self.create_timer(2.0, self.report)

    def on_state(self, msg):
        sample, usable = read_joints(msg, JOINTS)
        if not sample:
            return
        self.bad_sample = not usable
        if self.bad_sample:
            self.get_logger().warn("a rocker reading is not finite", throttle_duration_sec=2.0)
            return
        for name, (position, velocity) in sample.items():
            self.pos[name], self.vel[name] = position, velocity

    def ready_to_hold(self):
        """Capture the rest pose once the rover has settled."""
        if self.coupler.rest is not None:
            return True
        if not self.get_parameter("capture_rest").value:
            self.coupler.rest = [0.0, 0.0, 0.0]
            return True
        now = self.get_clock().now()
        if self.first_seen is None:
            self.first_seen = now
            return False
        waited = (now - self.first_seen).nanoseconds * 1e-9
        if waited < self.get_parameter("rest_capture_delay").value:
            return False
        self.coupler.capture(self.pos)
        degrees = ", ".join(f"{math.degrees(v):+.3f} deg" for v in self.coupler.rest)
        self.get_logger().info(f"rest pose captured: {degrees}")
        return True

    def step(self):
        if self.bad_sample or not all(j in self.pos for j in JOINTS) or not self.ready_to_hold():
            return
        gains = {name: self.get_parameter(name).value for name in GAINS}
        torque = self.coupler.step(
            self.pos,
            self.vel,
            1.0 / self.get_parameter("update_rate").value,
            gains["stiffness"],
            gains["damping"],
            gains["max_torque"],
            gains["max_torque_rate"],
            gains["velocity_filter_tau"],
        )
        self.pub.publish(Float64MultiArray(data=torque))

    def report(self):
        if self.coupler.rest is None:
            self.get_logger().warn("waiting for rocker joints on /joint_states")


def main():
    run_node(RockerCouplingNode)
