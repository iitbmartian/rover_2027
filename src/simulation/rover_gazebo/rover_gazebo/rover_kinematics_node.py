"""Turn a TwistStamped into steering angles and wheel speeds for a four-wheel-steer rover.

A thin wrapper: the maths is in kinematics.py. This node reads parameters, feeds the command in,
publishes the result, and hands the 8 steer and drive joints between the ideal group controllers
and the per-joint PID controllers when the mode crosses explicit_pid.

On shutdown it publishes zero wheel speeds. The group controllers hold their last command, so a
node that simply exits would leave the wheels turning.
"""

import math
import os
import signal

import rclpy
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from controller_manager_msgs.srv import SwitchController
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Float64, Float64MultiArray, String

from rover_gazebo.geometry import load_geometry
from rover_gazebo.kinematics import MODES, DriveLimits, FourWheelSteer
from rover_gazebo.params import bind_live, declare_from, read_into, require_positive
from rover_gazebo.qos import MODE_QOS

# Exactly one pair is active on the 8 joints at a time, so the two never have authority together.
IDEAL_CONTROLLERS = ("steer_controller", "wheel_controller")
PID_CONTROLLERS = ("steer_pid_controller", "wheel_pid_controller")


class RoverKinematicsNode(Node):
    def __init__(self):
        super().__init__("rover_kinematics")
        share = get_package_share_directory("rover_description")
        self.declare_parameter(
            "kinematics_file", os.path.join(share, "config", "rover_kinematics.yaml")
        )
        self.declare_parameter("controller_manager", "/controller_manager")
        self.declare_parameter("update_rate", 100.0)  # Hz
        self.declare_parameter("command_timeout", 0.5)  # s before commands lapse
        self.declare_parameter("mode", "ackermann")
        declare_from(self, DriveLimits())

        geometry = load_geometry(self.get_parameter("kinematics_file").value)
        dt = 1.0 / require_positive(self, "update_rate")
        mode = self.get_parameter("mode").value
        self.sim = FourWheelSteer(
            geometry.stations,
            geometry.wheel_radius,
            read_into(self, DriveLimits()),
            dt,
            mode=mode if mode in MODES else "ackermann",
        )
        bind_live(self, self.sim.limits)
        self.get_logger().info(
            f"wheelbase {geometry.wheelbase:.3f} m, track {geometry.track:.3f} m, "
            f"wheel radius {geometry.wheel_radius:.4f} m"
        )

        self.want = (0.0, 0.0, 0.0)
        self.last_cmd = self.get_clock().now()

        self.steer_pub = self.create_publisher(Float64MultiArray, "steer_controller/commands", 10)
        self.wheel_pub = self.create_publisher(Float64MultiArray, "wheel_controller/commands", 10)
        # targets for the per-joint controller to track, not commands for ros2_control
        self.steer_target_pub = self.create_publisher(
            Float64MultiArray, "explicit_pid_control/steer_target", 10
        )
        self.wheel_target_pub = self.create_publisher(
            Float64MultiArray, "explicit_pid_control/wheel_target", 10
        )
        self.aim_pub = self.create_publisher(Float64, "rover/steer_aim", 10)
        # stamped, to match Nav2, whose velocity chain runs with enable_stamped_cmd_vel
        self.create_subscription(TwistStamped, "cmd_vel", self.on_cmd, 10)
        self.create_subscription(String, "rover/steer_mode", self.on_mode, MODE_QOS)

        service = self.get_parameter("controller_manager").value.rstrip("/") + "/switch_controller"
        self.switch_cli = self.create_client(SwitchController, service)
        # Waiting here, before the node spins, cannot deadlock against a callback.
        if not self.switch_cli.wait_for_service(timeout_sec=5.0):
            self.get_logger().warn(
                f"{service} not available yet, the explicit_pid hand-off may fail on first use"
            )

        self.step_timer = self.create_timer(dt, self.step)

    def on_cmd(self, msg):
        t = msg.twist
        self.want = (t.linear.x, t.linear.y, t.angular.z)
        self.last_cmd = self.get_clock().now()
        if not all(math.isfinite(v) for v in self.want):
            self.get_logger().warn(
                "cmd_vel is not a finite number, treated as stop", throttle_duration_sec=5.0
            )

    def on_mode(self, msg):
        name = msg.data.strip().lower()
        if name not in MODES:
            self.get_logger().warn(f"unknown steer mode '{msg.data}', keeping {self.sim.mode}")
            return
        if name != self.sim.mode:
            self.get_logger().info(f"steer mode -> {name}")
        if self.sim.set_mode(name):
            self._switch_controllers(to_pid=name == "explicit_pid")

    def _switch_controllers(self, to_pid):
        """Hand the 8 joints between the ideal and the PID controllers.

        Fire and forget: this runs in a subscription callback on a single-threaded executor, so
        blocking for the answer would deadlock the node against itself.
        """
        if not self.switch_cli.service_is_ready():
            self.get_logger().warn(
                f"switch_controller not ready, could not switch " f"for explicit_pid={to_pid}"
            )
            return
        req = SwitchController.Request()
        req.activate_controllers = list(PID_CONTROLLERS if to_pid else IDEAL_CONTROLLERS)
        req.deactivate_controllers = list(IDEAL_CONTROLLERS if to_pid else PID_CONTROLLERS)
        req.strictness = SwitchController.Request.BEST_EFFORT
        req.activate_asap = True
        req.timeout = Duration(sec=2, nanosec=0)

        def done(fut):
            try:
                res = fut.result()
                log = self.get_logger().info if res.ok else self.get_logger().warn
                log(f"controller switch (to_pid={to_pid}): ok={res.ok} {res.message}")
            except Exception as exc:  # noqa: BLE001, a failed hand-off must not stop the node
                self.get_logger().warn(f"controller switch (to_pid={to_pid}) failed: {exc}")

        self.switch_cli.call_async(req).add_done_callback(done)

    def step(self):
        timeout = self.get_parameter("command_timeout").value
        age = (self.get_clock().now() - self.last_cmd).nanoseconds * 1e-9
        want = (0.0, 0.0, 0.0) if timeout > 0.0 and age > timeout else self.want
        cmd = self.sim.step(want)
        if cmd.kind == "pid_target":
            self.steer_target_pub.publish(Float64MultiArray(data=cmd.steer))
            self.wheel_target_pub.publish(Float64MultiArray(data=cmd.wheel))
        else:
            self.steer_pub.publish(Float64MultiArray(data=cmd.steer))
            self.wheel_pub.publish(Float64MultiArray(data=cmd.wheel))
        if cmd.aim is not None:
            self.aim_pub.publish(Float64(data=cmd.aim))

    def stop(self):
        """Zero the wheel speeds, on both paths. Torque nodes are deliberately left alone.

        The timer is cancelled first, a tick that is already queued would otherwise publish the
        old speed right after the stop.
        """
        self.step_timer.cancel()
        zeros = Float64MultiArray(data=[0.0] * 4)
        self.wheel_pub.publish(zeros)
        self.wheel_target_pub.publish(zeros)


def terminate(signum, frame):
    raise KeyboardInterrupt


def main():
    # rclpy would shut its context down on Ctrl-C before the finally block could publish the stop
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, terminate)
    node = RoverKinematicsNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        rclpy.spin_once(node, timeout_sec=0.1)  # let the middleware send it
        node.destroy_node()
        rclpy.shutdown()
