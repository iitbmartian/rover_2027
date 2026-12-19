"""The quick comparison without a simulator: made up wheel readings, the same for every filter.

ros2 run localisation_testing compare_filters.py clean|noisy|bias [--out folder]

It starts the wheel chain and the filters, publishes mobility/joint_states, and stops them again.
Run it with nothing else of the rover running. It takes about 75 s. GPS and the IMU are off.
"""

import argparse
import json
import math
import time
from pathlib import Path

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rover_localization_base.base_settings import WHEEL_INPUTS
from sensor_msgs.msg import JointState

from localisation_testing import installed, metrics, noise, running
from localisation_testing.drive import RADIUS_SCALE, SPEED, advance, steer_at
from localisation_testing.filters import (
    ALGORITHMS,
    chain_command,
    chain_input,
    instances,
    launch_command,
    start,
    stop,
    topic,
)
from localisation_testing.scenarios import Setup, table
from localisation_testing.sim_compare import pose_row, say, speed_row
from localisation_testing.usage import Usage

JOINTS = [f"{w}_{k}" for w in ("fl", "fr", "bl", "br") for k in ("drive", "steer")]
WHEEL_RADIUS = 0.14985  # m, of the rover geometry
START_UP = 8.0  # s for the launches
STANDING = 6.0  # s of standing still before the drive


def drive_stack_odometry(stamp, angle, omega):
    """What the drive stack's wheel_odometry reports for all wheels steered alike at `angle` and
    spinning at `omega`: no turn, and the speed it takes from the wheel radius it knows."""
    speed = omega * WHEEL_RADIUS
    msg = Odometry()
    msg.header.stamp = stamp
    msg.header.frame_id, msg.child_frame_id = "odom", "base_footprint"
    msg.twist.twist.linear.x = speed * math.cos(angle)
    msg.twist.twist.linear.y = speed * math.sin(angle)
    msg.twist.twist.angular.z = 0.0
    covariance = [0.0] * 36
    covariance[0] = covariance[7] = covariance[35] = 0.01
    covariance[14] = covariance[21] = covariance[28] = 1e6  # z, roll and pitch are not observed
    msg.twist.covariance = covariance
    return msg


class Driver(Node):
    def __init__(self, scenario, algorithms):
        super().__init__("compare_filters")
        self.scale = RADIUS_SCALE[scenario]
        self.joints = self.create_publisher(JointState, "mobility/joint_states", 10)
        # what the drive stack publishes, which the filters read in place of its wheel fit
        self.wheel_odom = self.create_publisher(Odometry, "mobility/wheel_odom", 10)
        self.rows = {name: [] for name in algorithms}
        self.speeds = {name: [] for name in algorithms}
        self.usage = {}
        self.track, self.track_speed = [], []
        self.position = (0.0, 0.0)
        self.started = time.monotonic()
        self.drive_start = None  # wall clock, s
        self.sampled = 0.0
        self.last = 0.0
        self.done = False
        for name in algorithms:
            self.create_subscription(
                Odometry, topic(name), lambda m, n=name: self.on_estimate(n, m), 50
            )
        self.create_timer(0.02, self.send)

    def on_estimate(self, name, msg):
        now = self.seconds()
        self.rows[name].append((now, *pose_row(msg)[1:]))
        self.speeds[name].append((now, speed_row(msg)[1]))

    def seconds(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def publish(self, angle, omega):
        msg = JointState(name=JOINTS, position=[0.0, angle] * 4, velocity=[omega, 0.0] * 4)
        msg.header.stamp = self.get_clock().now().to_msg()
        self.joints.publish(msg)
        self.wheel_odom.publish(drive_stack_odometry(msg.header.stamp, angle, omega))

    def send(self):
        now = time.monotonic()
        if now - self.sampled > 1.0:
            self.sampled = now
            for usage in self.usage.values():
                usage.sample()
        if now - self.started < STANDING:
            self.publish(0.0, 0.0)
            self.track.append((self.seconds(), 0.0, 0.0, 0.0))
            self.track_speed.append((self.seconds(), 0.0))
            return
        if self.drive_start is None:
            self.drive_start = now
            self.begin = self.seconds()
        t = now - self.drive_start
        angle = steer_at(t)
        if angle is None:
            self.done = True
            return
        self.publish(angle, SPEED / (WHEEL_RADIUS * self.scale))
        self.position = advance(self.position, angle, t - self.last)
        self.last = t
        self.track.append((self.seconds(), *self.position, 0.0))
        self.track_speed.append((self.seconds(), SPEED))


def run(
    scenario,
    out_dir,
    algorithms=tuple(ALGORITHMS),
    name=None,
    base="",
    wheel_inputs=("individual_wheels",),
):
    """Run one scenario, write <out_dir>/<name>.json and .log, return the result."""
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    name = name or f"quick_{scenario}"
    base = base or noise.write(out / f"{name}_base.yaml")
    use = Setup(imu=False, gps=False, noisy=scenario == "noisy")
    installed.require(use, wheel_inputs)
    filters = instances(algorithms, wheel_inputs)
    keys = [f.key for f in filters]
    processes = []
    started = time.monotonic()
    with open(out / f"{name}.log", "w") as log:
        try:
            say("starting the filters")
            processes.append(
                start(chain_command(use.noisy, False, base, chain_input(wheel_inputs)), log)
            )
            usage = {}
            for f in filters:
                command = launch_command(
                    f.algorithm, base=base, wheel_input=f.wheel_input, noisy=use.noisy, key=f.key
                )
                processes.append(start(command, log))
                usage[f.key] = Usage(processes[-1].pid)
            time.sleep(START_UP)
            rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
            driver = Driver(scenario, keys)
            driver.usage = usage
            try:
                say("checking the parameters of the running nodes")
                record = out / f"{name}_parameters.yaml"
                driver.started = float("inf")  # stands still for as long as the check takes
                checked = running.check(driver, base, algorithms, use, record, False, wheel_inputs)
                driver.started = time.monotonic()
                say("driving")
                while rclpy.ok() and not driver.done:
                    rclpy.spin_once(driver, timeout_sec=0.05)
                result = measure(driver, scenario, keys)
                result |= {
                    "noise": noise.defaults(base),
                    "parameters_checked": checked,
                    "wheel_inputs": list(wheel_inputs),
                }
            finally:
                driver.destroy_node()
                rclpy.try_shutdown()
        finally:
            say("stopping")
            stop(processes[::-1])
    result["wall_s"] = time.monotonic() - started
    (out / f"{name}.json").write_text(json.dumps(result, indent=1))
    return result


def measure(driver, scenario, algorithms):
    begin = driver.begin
    seconds = driver.seconds() - begin
    filters = {}
    for name in algorithms:
        rows = driver.rows[name]
        found = metrics.errors(rows, driver.track, begin)
        extra = {
            "rate_hz": sum(1 for row in rows if row[0] >= begin) / seconds,
            "speed_rms": metrics.speed_rms(driver.speeds[name], driver.track_speed, begin),
            "first_nan_s": metrics.first_not_finite(rows, begin),
            **(driver.usage[name].result(seconds, seconds) or {}),
        }
        filters[name] = None if found is None else {**found, **extra}
    paths = {name: metrics.series(driver.rows[name], begin) for name in algorithms}
    paths["truth"] = metrics.series(driver.track, begin)
    length, away = metrics.travelled([row for row in driver.track if row[0] >= begin])
    return {
        "kind": "quick",
        "world": "quick",
        "setup": scenario,
        "algorithms": list(algorithms),
        "drive_s": seconds,
        "drive_wall_s": seconds,
        "path_length": length,
        "max_away": away,
        "filters": filters,
        "gps": None,
        "paths": paths,
    }


def main():
    parser = argparse.ArgumentParser(description="compare the localisation filters on one drive")
    parser.add_argument("scenario", choices=sorted(RADIUS_SCALE))
    parser.add_argument(
        "--algorithm", nargs="*", choices=list(ALGORITHMS), default=list(ALGORITHMS)
    )
    parser.add_argument("--out", default="test-results/localisation", help="folder of the results")
    parser.add_argument(
        "--wheel-input", nargs="+", default=["individual_wheels"], choices=WHEEL_INPUTS
    )
    args = parser.parse_args()
    result = run(args.scenario, args.out, args.algorithm, wheel_inputs=tuple(args.wheel_input))
    print(table("quick", args.scenario, result))
