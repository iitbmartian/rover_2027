"""cmd_vel and the steering mode in, steering angles and wheel speeds out.

The maths is in rover_kinematics.drive. In explicit_pid mode the angles and speeds go to
control_node.py as targets, and this node switches which controllers drive the eight joints.
"""

import math
from dataclasses import fields

from builtin_interfaces.msg import Duration
from controller_manager_msgs.srv import SwitchController
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from rover_kinematics.drive import AIMED_MODES, MODES, DriveSolver, Limits
from rover_kinematics.geometry import load_geometry
from rover_ros_utils.params import guard_parameters
from rover_ros_utils.qos import LATCHED
from rover_ros_utils.runner import run_node
from std_msgs.msg import Float64, Float64MultiArray, String

from rover_gazebo.geometry_file import default_path

# exactly one of the two pairs is active on the steering and wheel joints at a time
IDEAL_CONTROLLERS = ("steer_controller", "wheel_controller")
PID_CONTROLLERS = ("steer_pid_controller", "wheel_pid_controller")


class RoverKinematicsNode(Node):
    def __init__(self):
        super().__init__("rover_kinematics")
        self.declare_parameter("kinematics_file", default_path())
        for field in fields(Limits):
            self.declare_parameter(field.name, field.default)
        self.declare_parameter("update_rate", 100.0)  # Hz
        self.declare_parameter("command_timeout", 0.5)  # s since the last cmd_vel
        self.declare_parameter("mode", "ackermann")
        self.declare_parameter("controller_manager", "controller_manager")
        guard_parameters(
            self,
            [f.name for f in fields(Limits)] + ["update_rate", "command_timeout"],
            positive=("update_rate",),
            fixed=("update_rate",),
        )

        geometry = load_geometry(self.get_parameter("kinematics_file").value)
        self.get_logger().info(
            f"wheelbase {geometry.wheelbase:.3f} m, track {geometry.track:.3f} m, "
            f"wheel radius {geometry.wheel_radius:.4f} m"
        )
        self.solver = DriveSolver(geometry, self.get_parameter("mode").value)
        self.want = [0.0, 0.0, 0.0]  # vx, vy, omega
        self.last_cmd = self.get_clock().now()

        def publisher(topic, kind=Float64MultiArray):
            return self.create_publisher(kind, topic, 10)

        self.steer_pub = publisher("steer_controller/commands")
        self.wheel_pub = publisher("wheel_controller/commands")
        self.steer_target_pub = publisher("explicit_pid_control/steer_target")
        self.wheel_target_pub = publisher("explicit_pid_control/wheel_target")
        self.aim_pub = publisher("rover/steer_aim", Float64)
        self.create_subscription(TwistStamped, "cmd_vel", self.on_cmd, 10)
        self.create_subscription(String, "rover/steer_mode", self.on_mode, LATCHED)

        manager = self.get_parameter("controller_manager").value
        self.switch_cli = self.create_client(SwitchController, f"{manager}/switch_controller")
        # waiting here is safe, the node is not spinning yet
        if not self.switch_cli.wait_for_service(timeout_sec=5.0):
            self.get_logger().warn(
                "switch_controller is not available, the explicit_pid hand off may fail"
            )

        self.dt = 1.0 / self.get_parameter("update_rate").value
        self.timer = self.create_timer(self.dt, self.step)

    def on_cmd(self, msg):
        t = msg.twist
        want = [t.linear.x, t.linear.y, t.angular.z]
        if not all(math.isfinite(v) for v in want):
            self.get_logger().warn("cmd_vel is not finite, ignored", throttle_duration_sec=2.0)
            return
        self.want = want
        self.last_cmd = self.get_clock().now()

    def on_mode(self, msg):
        name = msg.data.strip().lower()
        if name not in MODES:
            self.get_logger().warn(f"unknown steer mode '{msg.data}', keeping {self.solver.mode}")
            return
        if name == self.solver.mode:
            return
        self.get_logger().info(f"steer mode -> {name}")
        was_pid, now_pid = self.solver.mode == "explicit_pid", name == "explicit_pid"
        self.solver.set_mode(name)
        if was_pid != now_pid:
            self.switch_controllers(to_pid=now_pid)

    def switch_controllers(self, to_pid):
        """Move the joints between the group controllers and the PID ones.

        Not waited for: this runs in a callback, and blocking would deadlock the node.
        """
        if not self.switch_cli.service_is_ready():
            self.get_logger().warn(f"switch_controller not ready, explicit_pid={to_pid} not done")
            return
        request = SwitchController.Request()
        request.activate_controllers = list(PID_CONTROLLERS if to_pid else IDEAL_CONTROLLERS)
        request.deactivate_controllers = list(IDEAL_CONTROLLERS if to_pid else PID_CONTROLLERS)
        request.strictness = SwitchController.Request.BEST_EFFORT
        request.activate_asap = True
        request.timeout = Duration(sec=2, nanosec=0)

        def done(future):
            try:
                result = future.result()
                log = self.get_logger().info if result.ok else self.get_logger().warn
                log(f"controller switch (to_pid={to_pid}): ok={result.ok} {result.message}")
            except Exception as error:
                self.get_logger().warn(f"controller switch (to_pid={to_pid}) failed: {error}")

        self.switch_cli.call_async(request).add_done_callback(done)

    def step(self):
        def value(name):
            return self.get_parameter(name).value

        limits = Limits(**{f.name: value(f.name) for f in fields(Limits)})
        want = list(self.want)
        timeout = value("command_timeout")
        age = (self.get_clock().now() - self.last_cmd).nanoseconds * 1e-9
        if timeout > 0.0 and age > timeout:
            want = [0.0, 0.0, 0.0]

        angles, speeds = self.solver.step(want, limits, self.dt)
        if self.solver.mode in AIMED_MODES:
            self.aim_pub.publish(Float64(data=self.solver.steer_aim))
        if self.solver.mode == "explicit_pid":
            self.steer_target_pub.publish(Float64MultiArray(data=angles))
            self.wheel_target_pub.publish(Float64MultiArray(data=speeds))
        else:
            self.steer_pub.publish(Float64MultiArray(data=angles))
            self.wheel_pub.publish(Float64MultiArray(data=speeds))

    def stop(self):
        """Command the wheels to zero, on the way out."""
        self.timer.cancel()  # a late tick would send the old speed again
        zeros = Float64MultiArray(data=[0.0] * 4)
        self.wheel_pub.publish(zeros)
        self.wheel_target_pub.publish(zeros)


def main():
    run_node(RoverKinematicsNode, on_exit=lambda node: node.stop())
