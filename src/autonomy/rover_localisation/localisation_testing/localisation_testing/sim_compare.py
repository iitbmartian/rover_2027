"""One run of the comparison: Gazebo, the chosen filters on its data, one drive, the measurements.

Gazebo runs headless (gui:=false: the server alone) or with its window, in a partition of its own.
The truth is the simulator's odom. Everything started here is stopped here.
"""

import json
import math
import os
import time
from pathlib import Path

import rclpy
from controller_manager_msgs.srv import ListControllers
from geometry_msgs.msg import TransformStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rover_node_kit.node.qos import LATCHED
from rover_node_kit.node.topic_names import CMD_VEL, STEER_MODE
from sensor_msgs.msg import Imu, JointState, NavSatFix
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster

from localisation_testing import installed, metrics, noise, running
from localisation_testing.filters import (
    ALGORITHMS,
    START_TOPIC,
    chain_command,
    chain_input,
    gps_command,
    instances,
    launch_command,
    start,
    stop,
    topic,
)
from localisation_testing.scenarios import DRIVES, SETTLE, SETUPS, drive_time, segment_at
from localisation_testing.simulators import (
    SIMULATORS,
    UNITY_WAIT,
    gazebo_command,
    odometry_command,
    simulator_command,
)
from localisation_testing.usage import Usage

ACTIVE = {"steer_pid_controller", "wheel_pid_controller", "rocker_coupling_controller"}
SIMULATOR_NODES = {"controller_manager", "gz_ros_control"}
QUIET = 3.0  # s of listening for a simulator before starting one


def sim_command(world, gui=False, base=""):
    return gazebo_command(world, gui, base)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def pose_row(msg):
    p, yaw = msg.pose.pose.position, yaw_of(msg.pose.pose.orientation)
    return (msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, p.x, p.y, yaw)


def speed_row(msg):
    v = msg.twist.twist.linear
    return (msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, math.hypot(v.x, v.y))


def say(text):
    print(f"STAGE {text}", flush=True)


class Comparison(Node):
    """Records the truth, every filter and the GPS odometry, and drives the rover."""

    def __init__(self, world, algorithms, gps=False, sim_time=True):
        super().__init__(
            "localisation_comparison",
            parameter_overrides=[Parameter("use_sim_time", value=sim_time)],
        )
        self.world = world
        # a simulator without /clock stamps the truth with its own time: use the time it arrives
        self.stamp_on_arrival = not sim_time
        self.joint_messages = 0
        self.truth, self.truth_speed, self.gps = [], [], []
        self.rows = {name: [] for name in algorithms}
        self.speeds = {name: [] for name in algorithms}
        self.usage = {}
        self.fixes, self.gyro = [], []  # of the raw sensors, for the noise they really have
        self.create_subscription(
            NavSatFix,
            "/gps/fix",
            lambda m: self.fixes.append((m.latitude, m.longitude, m.altitude)),
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Imu,
            "/imu/data",
            lambda m: self.gyro.append(m.angular_velocity.z),
            qos_profile_sensor_data,
        )
        # best effort: a slow reliable subscriber can hold back the publisher inside the simulator
        self.create_subscription(Odometry, "/odom", self.on_truth, qos_profile_sensor_data)
        self.create_subscription(JointState, "/mobility/joint_states", self.on_joints, 10)
        self.create_subscription(
            Odometry, "/odometry/gps", lambda m: self.gps.append(pose_row(m)[:3]), 50
        )
        for name in algorithms:
            self.create_subscription(
                Odometry, topic(name), lambda m, n=name: self.on_estimate(n, m), 100
            )
        self.cmd = self.create_publisher(TwistStamped, CMD_VEL, 10)
        self.mode = self.create_publisher(String, STEER_MODE, LATCHED)
        self.controllers = self.create_client(
            ListControllers, "/controller_manager/list_controllers"
        )
        if gps:
            self.start_pub = self.create_publisher(Odometry, START_TOPIC, 10)
            self.create_timer(0.05, self.send_start)
            # the GPS conversion needs the heading of the rover to take the antenna offset out of a
            # fix. No filter publishes it here, so it is the IMU's, relative to the start.
            self.first_yaw = None
            self.tf = TransformBroadcaster(self)
            self.create_subscription(Imu, "/imu_relay", self.send_heading, qos_profile_sensor_data)

    def send_start(self):
        """The rover at the origin of odom: where the GPS conversion puts its first fix."""
        msg = Odometry(child_frame_id="base_footprint")
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "odom"
        msg.pose.pose.orientation.w = 1.0
        self.start_pub.publish(msg)

    def send_heading(self, msg):
        yaw = yaw_of(msg.orientation)
        if self.first_yaw is None:
            self.first_yaw = yaw
        turned = yaw - self.first_yaw
        out = TransformStamped(child_frame_id="base_footprint")
        out.header.stamp = msg.header.stamp
        out.header.frame_id = "odom"
        out.transform.rotation.z = math.sin(turned / 2)
        out.transform.rotation.w = math.cos(turned / 2)
        self.tf.sendTransform(out)

    def on_joints(self, _):
        self.joint_messages += 1

    def on_truth(self, msg):
        row, speed = pose_row(msg), speed_row(msg)
        if self.stamp_on_arrival:
            row, speed = (self.seconds(), *row[1:]), (self.seconds(), *speed[1:])
        self.truth.append(row)
        self.truth_speed.append(speed)

    def on_estimate(self, name, msg):
        self.rows[name].append(pose_row(msg))
        self.speeds[name].append(speed_row(msg))

    def require_quiet(self):
        """Fail if something already runs where the run is about to start. A left over simulator
        would take over the controllers of the new one, whose rover then never moves."""
        deadline = time.monotonic() + QUIET
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
        found = [name for name in self.get_node_names() if name in SIMULATOR_NODES]
        if found:
            raise RuntimeError(
                f"{', '.join(sorted(set(found)))} already running on ROS_DOMAIN_ID "
                f"{os.environ.get('ROS_DOMAIN_ID', '0')}: a simulator is left over or in use. "
                "Stop it (ps aux | grep 'gz sim') or use another domain (--domain)."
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

        self.spin_until(lambda: state["ready"], "active controllers", 180, [sim], ask)
        self.spin_until(lambda: self.truth, "ground truth on /odom", 30, [sim])

    def wait_for_unity(self, sim, gps):
        """Wait for Unity to connect and give everything a run needs: press Play in Unity."""
        say("waiting for Unity: press Play")
        self.spin_until(
            lambda: self.joint_messages and self.truth and self.gyro and (self.fixes or not gps),
            "Unity to publish /odom, /imu/data, /gps/fix and the wheel joint states",
            UNITY_WAIT,
            [sim],
        )

    def wait_sim(self, seconds, alive, each=lambda: None):
        begin = self.seconds()
        # a simulator slower than a tenth of real time is given up on
        self.spin_until(
            lambda: self.seconds() - begin >= seconds,
            "simulated time",
            30 + 10 * seconds,
            alive,
            each,
        )

    def drive(self, alive):
        """Drive the whole drive of the world, returns the simulated time at which it started."""
        begin = self.seconds()
        total = drive_time(self.world)
        state = {"mode": None, "sent": 0.0, "sample": 0.0, "told": -1}

        def command():
            if time.monotonic() - state["sample"] > 1.0:
                state["sample"] = time.monotonic()
                for usage in self.usage.values():
                    usage.sample()
            now = self.seconds()
            done = int(10 * (now - begin) / total)
            if done > state["told"]:
                state["told"] = done
                say(f"driving {min(100, 10 * done)} %")
            segment = segment_at(self.world, now - begin)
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

        self.wait_sim(total, alive, command)
        return begin


def measure(node, begin, wall, sim_seconds):
    """What was measured of every filter from `begin` on."""
    out = {}
    for name, rows in node.rows.items():
        found = metrics.errors(rows, node.truth, begin)
        moving = sum(1 for row in rows if row[0] >= begin)
        extra = {
            "rate_hz": moving / sim_seconds,
            "speed_rms": metrics.speed_rms(node.speeds[name], node.truth_speed, begin),
            "first_nan_s": metrics.first_not_finite(rows, begin),
        }
        if name in node.usage:
            extra.update(node.usage[name].result(wall, sim_seconds) or {})
        out[name] = None if found is None else {**found, **extra}
    return out


def run(  # noqa: PLR0915 - the stages of one run, in order
    world, setup, out_dir, algorithms=tuple(ALGORITHMS), gui=False, name=None, base="",
    simulator="gazebo", wheel_inputs=("individual_wheels",),
):  # fmt: skip
    """Run one world with one setup, write <out_dir>/<name>.json and .log, return the result.

    base is the base settings file of the run, an empty one the file of rover_localization_base.
    What the nodes really run with goes to <name>_parameters.yaml. simulator is "gazebo", which the
    run starts and stops, or "unity", which a person starts: see simulators.py.
    """
    use = SETUPS[setup]
    installed.require(use, wheel_inputs)
    filters = instances(algorithms, wheel_inputs)
    keys = [f.key for f in filters]
    sim_time = SIMULATORS[simulator].sim_time
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    name = name or f"{world}_{setup}"
    base = base or noise.write(out / f"{name}_base.yaml")
    env = {"GZ_PARTITION": f"localisation_{os.getpid()}"} if simulator == "gazebo" else {}
    processes = []
    started = time.monotonic()
    with open(out / f"{name}.log", "w") as log:
        # SIGINT is left to Python, so that a cancelled run still stops what it started
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        node = Comparison(world, keys, use.gps, sim_time)

        def launch(command, environment=None):
            process = start(command, log, environment)
            processes.append(process)
            return process

        try:
            if simulator == "gazebo":
                node.require_quiet()
                say("starting Gazebo")
            else:
                say("starting the drive stack and the endpoint for Unity")
            sim = launch(simulator_command(simulator, world, gui, base), env)
            if simulator == "gazebo":
                node.wait_for_controllers(sim)
            else:
                node.wait_for_unity(sim, use.gps)
            if simulator == "gazebo":
                launch(odometry_command())
            say("starting the filters")
            launch(chain_command(use.noisy, sim_time, base, chain_input(wheel_inputs)))
            if use.gps:
                launch(gps_command(use_sim_time=sim_time, base=base))
            for f in filters:
                filter_process = launch(
                    launch_command(
                        f.algorithm,
                        use.imu,
                        use.gps,
                        sim_time,
                        base,
                        f.wheel_input,
                        use.noisy,
                        f.key,
                    )
                )
                node.usage[f.key] = Usage(filter_process.pid)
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
            say("checking the parameters of the running nodes")
            checked = running.check(
                node, base, algorithms, use, out / f"{name}_parameters.yaml", sim_time, wheel_inputs
            )
            say("standing still")
            node.fixes.clear()
            node.gyro.clear()
            node.wait_sim(SETTLE, [sim])
            measured = metrics.noise_measured(node.fixes, node.gyro)
            for usage in node.usage.values():
                usage.sample()
            wall_begin = time.monotonic()
            begin = node.drive([sim])
            wall = time.monotonic() - wall_begin
            sim_seconds = node.seconds() - begin
            for usage in node.usage.values():
                usage.sample()
            truth = node.truth
            length, away = metrics.travelled([row for row in truth if row[0] >= begin])
            paths = {a: metrics.series(node.rows[a], begin) for a in keys}
            paths["truth"] = metrics.series(truth, begin)
            result = {
                "kind": "sim",
                "simulator": simulator,
                "world": world,
                "setup": setup,
                "gui": bool(gui),
                "algorithms": keys,
                "wheel_inputs": list(wheel_inputs),
                "drive": [list(segment) for segment in DRIVES[world].segments],
                "drive_s": sim_seconds,
                "drive_wall_s": wall,
                "real_time_factor": sim_seconds / wall,
                "path_length": length,
                "max_away": away,
                "filters": measure(node, begin, wall, sim_seconds),
                "gps": metrics.position_errors(node.gps, truth, begin, begin) if use.gps else None,
                "noise": noise.defaults(base),
                "noise_measured": measured,
                "parameters_checked": checked,
                "paths": paths,
            }
        finally:
            say("stopping")
            node.destroy_node()
            rclpy.try_shutdown()
            stop(processes[::-1])
    result["wall_s"] = time.monotonic() - started
    (out / f"{name}.json").write_text(json.dumps(result, indent=1))
    return result
