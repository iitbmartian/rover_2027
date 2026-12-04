"""The quick comparison without a simulator: made up wheel readings, the same for every filter.

ros2 run localisation_testing compare_filters.py clean|noisy|bias [--out file.json]

It starts the launch files itself (rover_ekf runs the wheel chain, the others join it, each on
/compare/<name>), publishes mobility/joint_states, and stops them again. Run it with nothing else
of the rover running. It takes about 75 s. GPS and the IMU are off.
"""

import argparse
import json
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState

from localisation_testing.drive import RADIUS_SCALE, SPEED, advance, errors, steer_at
from localisation_testing.filters import FILTERS, launch_command, start, stop, topic

JOINTS = [f"{w}_{k}" for w in ("fl", "fr", "bl", "br") for k in ("drive", "steer")]
WHEEL_RADIUS = 0.14985  # m, of the rover geometry
START_UP = 8.0  # s for the launches
STANDING = 6.0  # s of standing still before the drive


class Driver(Node):
    def __init__(self, scenario):
        super().__init__("compare_filters")
        self.scale = RADIUS_SCALE[scenario]
        self.joints = self.create_publisher(JointState, "mobility/joint_states", 10)
        self.rows = {name: [] for name in FILTERS}
        self.track = []
        self.position = (0.0, 0.0)
        self.started = time.monotonic()
        self.drive_start = None
        self.last = 0.0
        self.done = False
        for name in FILTERS:
            self.create_subscription(
                Odometry, topic(name), lambda m, n=name: self.on_estimate(n, m), 50
            )
        self.create_timer(0.02, self.send)

    def on_estimate(self, name, msg):
        if self.drive_start is not None:
            p = msg.pose.pose.position
            self.rows[name].append((time.monotonic() - self.drive_start, p.x, p.y))

    def publish(self, angle, omega):
        msg = JointState(name=JOINTS, position=[0.0, angle] * 4, velocity=[omega, 0.0] * 4)
        msg.header.stamp = self.get_clock().now().to_msg()
        self.joints.publish(msg)

    def send(self):
        now = time.monotonic()
        if now - self.started < STANDING:
            self.publish(0.0, 0.0)
            return
        if self.drive_start is None:
            self.drive_start = now
        t = now - self.drive_start
        angle = steer_at(t)
        if angle is None:
            self.done = True
            return
        self.publish(angle, SPEED / (WHEEL_RADIUS * self.scale))
        self.position = advance(self.position, angle, t - self.last)
        self.last = t
        self.track.append((t, *self.position))


def run(scenario):
    """{filter: errors or None} of one drive."""
    processes = []
    try:
        for name in FILTERS:
            processes.append(start(launch_command(name, noisy=scenario == "noisy")))
        time.sleep(START_UP)
        rclpy.init()
        driver = Driver(scenario)
        try:
            while rclpy.ok() and not driver.done:
                rclpy.spin_once(driver, timeout_sec=0.05)
            return {name: errors(rows, driver.track) for name, rows in driver.rows.items()}
        finally:
            driver.destroy_node()
            rclpy.try_shutdown()
    finally:
        stop(processes)


def table(results):
    lines = [f"{'filter':12s} {'rms m':>8s} {'final m':>8s} {'max m':>8s}"]
    for name, r in results.items():
        if r is None:
            lines.append(f"{name:12s} no estimate")
        else:
            lines.append(f"{name:12s} {r['rms']:8.3f} {r['final']:8.3f} {r['max']:8.3f}")
    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description="compare the localisation filters on one drive")
    parser.add_argument("scenario", choices=sorted(RADIUS_SCALE))
    parser.add_argument("--out", help="also write the results as JSON")
    args = parser.parse_args()
    results = run(args.scenario)
    print(table(results))
    if args.out:
        with open(args.out, "w") as f:
            json.dump(results, f, indent=1)
