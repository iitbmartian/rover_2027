#!/usr/bin/env python3
"""Drive a fixed course through the running stack and score how Unity's rover follows it.

Start the stack and press Play first, then:

    python3 drive_check.py --out result.json
    python3 drive_check.py --out result.json --ros-args -p use_sim_time:=true   # lockstep

The course goes through ackermann (forward, arc, reverse), crab, spot, explicit and a brake at
speed.
Commands go in as the teleop's do (cmd_vel_teleop through twist_mux). Scores per part:

    steer_rms, steer_end   rad, steering angle against mobility/wheel_setpoints (end: the last 1 s)
    drive_rms              rad/s, wheel speed against the setpoint over the second half
    path, turn             m and deg travelled, from Unity's ground truth (odom)
    odom_path, odom_turn   the same from wheel odometry (mobility/wheel_odom)
"""

import argparse
import json
import math
import sys
import time
from dataclasses import dataclass, field

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from rover_msgs.msg import WheelFeedback
from rover_msgs.srv import SetSteerMode
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from std_srvs.srv import SetBool

WHEELS = ("fl", "fr", "bl", "br")


@dataclass(frozen=True)
class Part:
    """One part of the course: what is commanded, and for how long."""

    name: str
    mode: str
    seconds: float
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0
    steer_rate: float = 0.0  # explicit mode
    brake: bool = False  # ask for the brake halfway through


COURSE = (
    Part("forward", "ackermann", 6.0, vx=0.4),
    Part("arc", "ackermann", 7.0, vx=0.3, wz=0.3),
    Part("reverse", "ackermann", 5.0, vx=-0.3),
    Part("crab", "crab", 6.0, vx=0.2, vy=0.2),
    Part("spot", "spot", 7.0, wz=0.5),
    Part("explicit_aim", "explicit", 2.0, steer_rate=0.3),
    Part("explicit_drive", "explicit", 5.0, vx=0.3),
    Part("explicit_back", "explicit", 2.0, steer_rate=-0.3),
    Part("brake", "ackermann", 6.0, vx=0.6, brake=True),
)


@dataclass
class Track:
    """The pose changes of one odometry stream."""

    path: float = 0.0
    turn: float = 0.0
    last: tuple = None

    def take(self, message):
        p, q = message.pose.pose.position, message.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if self.last is not None:
            x, y, was = self.last
            self.path += math.hypot(p.x - x, p.y - y)
            self.turn += math.atan2(math.sin(yaw - was), math.cos(yaw - was))
        self.last = (p.x, p.y, yaw)

    def reset(self):
        self.path, self.turn = 0.0, 0.0


@dataclass
class Samples:
    """(time, steering errors, drive errors) of one part."""

    rows: list = field(default_factory=list)

    @staticmethod
    def rms(values):
        return math.sqrt(sum(v * v for v in values) / len(values)) if values else None

    def score(self, seconds):
        steer = [e for _, s, _ in self.rows for e in s]
        end = [abs(e) for t, s, _ in self.rows if t > seconds - 1.0 for e in s]
        drive = [e for t, _, d in self.rows if t > seconds / 2 for e in d]
        return {
            "steer_rms": self.rms(steer),
            "steer_end": max(end) if end else None,
            "drive_rms": self.rms(drive),
            "samples": len(self.rows),
        }


class DriveCheck(Node):
    """Drives the course and prints one row per part."""

    def __init__(self):
        super().__init__("drive_check")
        self.cmd = self.create_publisher(TwistStamped, "cmd_vel_teleop", 10)
        self.rate = self.create_publisher(Float64, "mobility/steer_rate_cmd", 10)
        self.mode_client = self.create_client(SetSteerMode, "mobility/set_steer_mode")
        self.brake_client = self.create_client(SetBool, "safety/brake_request")
        self.truth, self.wheels = Track(), Track()
        self.setpoint, self.samples, self.started = {}, None, 0.0
        self.create_subscription(Odometry, "odom", self.truth.take, 50)
        self.create_subscription(Odometry, "mobility/wheel_odom", self.wheels.take, 50)
        self.create_subscription(JointState, "mobility/wheel_setpoints", self.on_setpoint, 50)
        self.create_subscription(WheelFeedback, "mobility/wheel_feedback", self.on_feedback, 50)
        self.feedback = 0
        self.series, self.part = [], ""  # every sample of every part, for --series

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_setpoint(self, message):
        for i, name in enumerate(message.name):
            if name.endswith("steer") and i < len(message.position):
                self.setpoint[name] = message.position[i]
            elif name.endswith("drive") and i < len(message.velocity):
                self.setpoint[name] = message.velocity[i]

    def on_feedback(self, message):
        self.feedback += 1
        if self.samples is None or len(self.setpoint) < 8:
            return
        steer, drive = [], []
        for wheel, module in zip(WHEELS, message.modules, strict=True):
            steer.append(module.steer_position - self.setpoint[f"{wheel}_steer"])
            drive.append(module.drive_velocity - self.setpoint[f"{wheel}_drive"])
        self.samples.rows.append((self.now() - self.started, steer, drive))
        self.series.append(
            [
                self.part,
                self.now() - self.started,
                [self.setpoint[f"{w}_steer"] for w in WHEELS],
                [m.steer_position for m in message.modules],
                [self.setpoint[f"{w}_drive"] for w in WHEELS],
                [m.drive_velocity for m in message.modules],
            ]
        )

    def spin_for(self, seconds, part=None):
        """Keep the command of a part (none: stand still) going for this long on the node clock."""
        part = part or Part("still", "", seconds)
        end, sent = self.now() + seconds, 0.0
        while rclpy.ok() and self.now() < end:
            if self.now() - sent >= 0.05:
                sent = self.now()
                twist = TwistStamped()
                twist.header.stamp = self.get_clock().now().to_msg()
                twist.twist.linear.x, twist.twist.linear.y = part.vx, part.vy
                twist.twist.angular.z = part.wz
                self.cmd.publish(twist)
                self.rate.publish(Float64(data=part.steer_rate))
            rclpy.spin_once(self, timeout_sec=0.01)

    def call(self, client, request):
        future = client.call_async(request)
        while rclpy.ok() and not future.done():
            self.spin_for(0.05)
        return future.result()

    def wait_ready(self, timeout):
        """True when the stack answers and Unity's rover reports, within timeout s of wall time."""
        deadline = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            ready = self.mode_client.service_is_ready() and self.brake_client.service_is_ready()
            if ready and self.feedback > 20 and self.truth.last is not None:
                return True
        return False

    def run(self, part):
        reply = self.call(self.mode_client, SetSteerMode.Request(mode=part.mode))
        self.spin_for(1.0)
        self.truth.reset()
        self.wheels.reset()
        self.samples, self.started, self.part = Samples(), self.now(), part.name
        row = {"part": part.name, "mode_ok": reply.success}
        if part.brake:
            self.spin_for(part.seconds / 2, part)
            before = self.truth.path
            self.call(self.brake_client, SetBool.Request(data=True))
            self.spin_for(part.seconds / 2, part)
            row["stop_distance"] = self.truth.path - before
        else:
            self.spin_for(part.seconds, part)
        samples, self.samples = self.samples, None
        row |= samples.score(part.seconds)
        self.spin_for(2.0)  # stand still between the parts
        if part.brake:
            self.call(self.brake_client, SetBool.Request(data=False))
        row |= {
            "path": self.truth.path,
            "turn": math.degrees(self.truth.turn),
            "odom_path": self.wheels.path,
            "odom_turn": math.degrees(self.wheels.turn),
        }
        return row


def show(row):
    cells = []
    for key, value in row.items():
        cells.append(f"{key}={value:.3f}" if isinstance(value, float) else f"{key}={value}")
    print("  ".join(cells), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--out", help="write the scores to this JSON file")
    parser.add_argument("--series", help="write [part, t, steer set, steer, drive set, drive] rows")
    parser.add_argument("--parts", nargs="*", help="only these parts of the course")
    options = parser.parse_args(remove_ros_args(sys.argv)[1:])
    rclpy.init()
    node = DriveCheck()
    if not node.wait_ready(180):
        sys.exit("no answer: is the stack up and Unity playing?")
    node.spin_for(3.0)
    rows = []
    for part in COURSE:
        if options.parts and part.name not in options.parts:
            continue
        rows.append(node.run(part))
        show(rows[-1])
    if options.out:
        with open(options.out, "w", encoding="utf-8") as out:
            json.dump(rows, out, indent=2)
    if options.series:
        with open(options.series, "w", encoding="utf-8") as out:
            json.dump(node.series, out)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
