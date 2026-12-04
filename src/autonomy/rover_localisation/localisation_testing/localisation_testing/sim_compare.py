"""One run of the comparison: headless Gazebo, all five filters on its data, one drive, a report.

Gazebo is started without a window (gui:=false: the server alone, rendering headless), in a
partition of its own. The truth is the simulator's odom. Everything started here is stopped here.
"""

import json
import math
import os
import time
from pathlib import Path

import rclpy
from controller_manager_msgs.srv import ListControllers
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rover_drive_io.topics import CMD_VEL, STEER_MODE
from rover_ros_utils.qos import LATCHED
from std_msgs.msg import String

from localisation_testing.filters import FILTERS, launch_command, start, stop, topic
from localisation_testing.metrics import errors, offset_errors, travelled
from localisation_testing.scenarios import DRIVE, SETTLE, SETUPS, drive_time, segment_at, table

ACTIVE = {"steer_pid_controller", "wheel_pid_controller", "rocker_coupling_controller"}
SIM_COMMAND = ["ros2", "launch", "rover_bringup", "sim.launch.py"]
HEADLESS = ["gui:=false", "teleop_gui:=false"]


def pose_row(msg):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    return (msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, p.x, p.y, yaw)


class Comparison(Node):
    """Records the truth, every filter and the GPS odometry, and drives the rover."""

    def __init__(self):
        super().__init__(
            "localisation_comparison", parameter_overrides=[Parameter("use_sim_time", value=True)]
        )
        self.truth, self.gps = [], []
        self.rows = {name: [] for name in FILTERS}
        # best effort: a slow reliable subscriber can hold back the publisher inside the simulator
        self.create_subscription(
            Odometry, "/odom", lambda m: self.truth.append(pose_row(m)), qos_profile_sensor_data
        )
        self.create_subscription(
            Odometry, "/odometry/gps", lambda m: self.gps.append(pose_row(m)[:3]), 50
        )
        for name in FILTERS:
            self.create_subscription(
                Odometry, topic(name), lambda m, n=name: self.rows[n].append(pose_row(m)), 100
            )
        self.cmd = self.create_publisher(TwistStamped, CMD_VEL, 10)
        self.mode = self.create_publisher(String, STEER_MODE, LATCHED)
        self.controllers = self.create_client(
            ListControllers, "/controller_manager/list_controllers"
        )

    def seconds(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def spin_until(self, condition, what, timeout, alive, each=lambda: None):
        """Spin until condition() holds. timeout is in wall seconds."""
        deadline = time.monotonic() + timeout
        while not condition():
            for process in alive:
                if process.poll() is not None:
                    raise RuntimeError(f"{process.args} ended while waiting for {what}")
            if time.monotonic() > deadline:
                raise RuntimeError(f"timed out after {timeout:.0f} s waiting for {what}")
            each()
            rclpy.spin_once(self, timeout_sec=0.01)

    def wait_for_controllers(self, sim):
        state = {"future": None, "next": 0.0, "ready": False}

        def ask():
            future = state["future"]
            if future is not None and future.done():
                found = {c.name for c in future.result().controller if c.state == "active"}
                state["ready"], state["future"] = found >= ACTIVE, None
            elif future is None and time.monotonic() > state["next"]:
                if self.controllers.service_is_ready():
                    state["future"] = self.controllers.call_async(ListControllers.Request())
                state["next"] = time.monotonic() + 1.0

        self.spin_until(lambda: state["ready"], "active controllers", 150, [sim], ask)
        self.spin_until(lambda: self.truth, "ground truth on /odom", 30, [sim])

    def wait_sim(self, seconds, alive, each=lambda: None):
        begin = self.seconds()
        # a simulator slower than a fifth of real time is given up on
        self.spin_until(
            lambda: self.seconds() - begin >= seconds,
            "simulated time",
            30 + 5 * seconds,
            alive,
            each,
        )

    def drive(self, alive):
        """Drive the whole of DRIVE, returns the simulated time at which it started."""
        begin = self.seconds()
        state = {"mode": None, "sent": 0.0}

        def command():
            now = self.seconds()
            segment = segment_at(now - begin)
            if segment is None or now - state["sent"] < 0.05:
                return
            mode, vx, vy, wz = segment[:4]
            if mode != state["mode"]:
                self.mode.publish(String(data=mode))
                state["mode"] = mode
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "base_link"
            msg.twist.linear.x, msg.twist.linear.y, msg.twist.angular.z = vx, vy, wz
            self.cmd.publish(msg)
            state["sent"] = now

        self.wait_sim(drive_time(), alive, command)
        return begin


def run(world, setup, out_dir):
    """Run one world with one setup, write <out_dir>/<world>_<setup>.json and .log, return it."""
    use = SETUPS[setup]
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    name = f"{world}_{setup}"
    env = {"GZ_PARTITION": f"localisation_{os.getpid()}"}
    processes = []
    with open(out / f"{name}.log", "w") as log:
        rclpy.init()
        node = Comparison()
        try:
            sim = start([*SIM_COMMAND, f"world:={world}.sdf", *HEADLESS], log, env)
            processes.append(sim)
            node.wait_for_controllers(sim)
            filters = [
                start(launch_command(f, use.imu, use.gps, use.noisy, use_sim_time=True), log, env)
                for f in FILTERS
            ]
            processes += filters
            # a filter that never publishes is reported as such, it does not stop the others
            deadline = time.monotonic() + 60
            node.spin_until(
                lambda: all(node.rows.values()) or time.monotonic() > deadline,
                "the filters",
                90,
                [sim],
            )
            if use.gps:
                node.spin_until(lambda: node.gps, "odometry/gps", 60, [sim])
            node.wait_sim(SETTLE, [sim])
            begin = node.drive([sim])
            truth = node.truth
            moving = [row for row in truth if row[0] >= begin]
            length, away = travelled(moving)
            result = {
                "world": world,
                "setup": setup,
                "drive": [list(segment) for segment in DRIVE],
                "path_length": length,
                "max_away": away,
                "filters": {f: errors(node.rows[f], truth, begin) for f in FILTERS},
                "gps": offset_errors(node.gps, truth, begin, begin) if use.gps else None,
            }
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
            stop(processes)
    (out / f"{name}.json").write_text(json.dumps(result, indent=1))
    print(table(world, setup, result), flush=True)
    return result
