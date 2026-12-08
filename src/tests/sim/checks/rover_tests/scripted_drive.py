"""Acceptance drive of the drive stack: drive a fixed sequence and judge how well it was tracked.

Measured over the last `window` seconds of every segment:
    steering  per joint 95th percentile of |target - angle| below max_steer_error_deg
    driving   per joint |mean error| below drive_rel_tol * |target| + drive_abs_tol
    parked or steering in place: the body stays still, and a parked wheel does not shake

Needs a running drive stack with publish_odom:=true. It releases the e-stop once, then drives.
Exits with 1 if a segment fails.

    ros2 run rover_tests scripted_drive.py
    ros2 run rover_tests scripted_drive.py --ros-args -p sequence:=hold
    ros2 run rover_tests scripted_drive.py --ros-args -p use_sim_time:=true -p start_delay:=15.0
"""

import math

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rover_drive_adapter.joints.joint_names import DRIVE_JOINTS, STEER_JOINTS
from rover_drive_adapter.messages.joint_state_msg import JointStateMsg
from rover_node_kit.node.qos import LATCHED
from rover_node_kit.node.topic_names import CMD_VEL, JOINT_STATES, SETPOINTS, STEER_MODE, WHEEL_ODOM
from rover_test_utils.estop import EstopRelease
from sensor_msgs.msg import JointState
from std_msgs.msg import String

# (label, mode, vx, vy, wz, seconds[, check])  check: 'all' (default), 'steer_only' or 'hold'
SEQUENCES = {
    "default": [
        ("settle", "ackermann", 0.0, 0.0, 0.0, 2.0),
        ("forward", "ackermann", 0.6, 0.0, 0.0, 4.0),
        ("arc_left", "ackermann", 0.5, 0.0, 0.5, 5.0),
        ("reverse", "ackermann", -0.4, 0.0, 0.0, 3.0),  # longer hits a wall of empty_world
        ("stop", "ackermann", 0.0, 0.0, 0.0, 2.0),
        ("crab_45", "crab", 0.3, 0.3, 0.0, 5.0),
        ("crab_right", "crab", 0.0, -0.4, 0.0, 5.0),
        ("explicit_zero", "explicit", 0.0, 0.0, 0.0, 3.0),  # entry sweep to straight
        ("explicit_aim", "explicit", 0.0, 0.0, 0.3, 2.0, "steer_only"),  # aim to 0.6 rad
        ("explicit_roll", "explicit", 0.4, 0.0, 0.0, 4.0),
        ("spot_left", "spot", 0.0, 0.0, 0.5, 5.0),
        ("final_stop", "ackermann", 0.0, 0.0, 0.0, 3.0),
    ],
    # parked holds at 0 deg, at an explicit aim of about 43 deg, and sideways
    "hold": [
        ("settle", "ackermann", 0.0, 0.0, 0.0, 2.0),
        ("hold_straight", "ackermann", 0.0, 0.0, 0.0, 10.0, "hold"),
        ("aim", "explicit", 0.0, 0.0, 0.3, 2.5, "steer_only"),
        ("hold_aimed", "explicit", 0.0, 0.0, 0.0, 10.0, "hold"),
        ("crab_move", "crab", 0.0, 0.3, 0.0, 3.0),
        ("hold_crab", "crab", 0.0, 0.0, 0.0, 10.0, "hold"),
        ("final_stop", "ackermann", 0.0, 0.0, 0.0, 2.0),
    ],
}


def percentile95(values):
    ordered = sorted(values)
    return ordered[min(len(ordered) - 1, int(0.95 * len(ordered)))]


def jitter(path):
    """Back and forth travel: the whole path minus the net change, so a slow creep scores 0."""
    return sum(abs(b - a) for a, b in zip(path, path[1:], strict=False)) - abs(path[-1] - path[0])


def judge(result, limits):
    """(steering error deg, drive error as % of tolerance, jitter deg or None, passed)."""
    steer = max((percentile95(e) for e in result["steer"].values()), default=math.inf)
    shake = None
    if result["check"] in ("hold", "steer_only"):
        drive = 100.0 * result["max_speed"] / limits["still_tol"]  # the body must stay still
    else:
        drive = 0.0 if result["drive"] else math.inf
        for samples in result["drive"].values():
            target = sum(abs(sp) for sp, _ in samples) / len(samples)
            error = abs(sum(e for _, e in samples) / len(samples))
            tolerance = limits["drive_rel_tol"] * target + limits["drive_abs_tol"]
            drive = max(drive, 100.0 * error / tolerance)
    passed = steer <= limits["max_steer_error_deg"] and drive <= 100.0
    if result["check"] == "hold":
        shake = max((jitter(p) for p in result["path"].values() if len(p) > 1), default=0.0)
        passed = passed and shake <= limits["max_hold_jitter_deg"]
    return steer, drive, shake, passed


class ScriptedDriveNode(Node):
    def __init__(self, **node_kwargs):
        super().__init__("scripted_drive", **node_kwargs)

        def declare(name, default):
            return self.declare_parameter(name, default).value

        self.sequence = SEQUENCES[declare("sequence", "default")]
        self.window = declare("window", 1.0)
        self.start_delay = declare("start_delay", 2.0)
        self.limits = {
            "max_steer_error_deg": declare("max_steer_error_deg", 3.0),
            "drive_rel_tol": declare("drive_rel_tol", 0.10),
            "drive_abs_tol": declare("drive_abs_tol", 0.1),  # rad/s
            "still_tol": declare("still_tol", 0.05),  # m/s
            "max_hold_jitter_deg": declare("max_hold_jitter_deg", 0.5),
        }
        self.cmd = self.create_publisher(TwistStamped, CMD_VEL, 10)
        self.mode = self.create_publisher(String, STEER_MODE, LATCHED)
        self.create_subscription(JointState, SETPOINTS, self.on_setpoints, 10)
        self.create_subscription(JointState, JOINT_STATES, self.on_joints, 10)
        self.create_subscription(Odometry, WHEEL_ODOM, self.on_odometry, 10)
        self.setpoints, self.pos, self.vel = {}, {}, {}
        self.speed = 0.0
        self.index, self.started, self.begin = -1, None, None
        self.results, self.current = [], None
        self.passed = None  # set when the sequence is over
        self.release = EstopRelease(self)  # asked once at the start, a later stop stays
        self.create_timer(0.02, self.tick)

    def on_setpoints(self, msg):
        pos, vel, _ = JointStateMsg.to_dicts(msg)
        self.setpoints.update({j: pos[j] for j in STEER_JOINTS if j in pos})
        self.setpoints.update({j: vel[j] for j in DRIVE_JOINTS if j in vel})

    def on_joints(self, msg):
        pos, vel, _ = JointStateMsg.to_dicts(msg)
        self.pos.update(pos)
        self.vel.update(vel)

    def on_odometry(self, msg):
        t = msg.twist.twist
        self.speed = math.hypot(t.linear.x, t.linear.y)

    def next_segment(self, now):
        if self.current:
            self.results.append(self.current)
        self.index += 1
        if self.index >= len(self.sequence):
            self.finish()
            return False
        label, mode = self.sequence[self.index][:2]
        check = self.sequence[self.index][6] if len(self.sequence[self.index]) > 6 else "all"
        self.mode.publish(String(data=mode))
        self.started = now
        self.current = {
            "label": label,
            "check": check,
            "steer": {},
            "drive": {},
            "path": {},
            "max_speed": 0.0,
        }
        self.get_logger().info(f"segment {label} ({mode})")
        return True

    def record(self, elapsed, duration):
        hold = self.current["check"] == "hold"
        if hold and elapsed >= 1.0:
            for j in STEER_JOINTS:
                if j in self.pos:
                    self.current["path"].setdefault(j, []).append(math.degrees(self.pos[j]))
        if elapsed < (1.0 if hold else duration - self.window):
            return
        for j in STEER_JOINTS:
            if j in self.setpoints and j in self.pos:
                error = abs(math.degrees(self.setpoints[j] - self.pos[j]))
                self.current["steer"].setdefault(j, []).append(error)
        for j in DRIVE_JOINTS:
            if j in self.setpoints and j in self.vel:
                sample = (self.setpoints[j], self.setpoints[j] - self.vel[j])
                self.current["drive"].setdefault(j, []).append(sample)
        self.current["max_speed"] = max(self.current["max_speed"], self.speed)

    def tick(self):
        if self.passed is not None:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if now == 0.0:
            return  # simulated time has not started
        if not self.release.step():
            return  # the rover starts stopped
        if self.begin is None:
            self.begin = now
        if now - self.begin < self.start_delay:
            return
        if self.index < 0 or now - self.started >= self.sequence[self.index][5]:
            if not self.next_segment(now):
                return
        _, _, vx, vy, wz, duration = self.sequence[self.index][:6]
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.twist.linear.x, msg.twist.linear.y, msg.twist.angular.z = vx, vy, wz
        self.cmd.publish(msg)
        self.record(now - self.started, duration)

    def finish(self):
        self.passed = True
        lines = [f"{'segment':14s} {'steer p95 deg':>13s} {'drive % tol':>11s}"]
        for result in self.results:
            steer, drive, shake, passed = judge(result, self.limits)
            self.passed = self.passed and passed
            extra = "" if shake is None else f"  back and forth {shake:.2f} deg"
            lines.append(
                f"{result['label']:14s} {steer:13.2f} {drive:11.1f}  "
                f"{'ok' if passed else 'FAIL'}{extra}"
            )
        lines.append("RESULT: " + ("PASS" if self.passed else "FAIL"))
        self.get_logger().info("\n" + "\n".join(lines))


def main():
    rclpy.init()
    node = ScriptedDriveNode()
    try:
        while rclpy.ok() and node.passed is None:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        passed = node.passed
        node.destroy_node()
        rclpy.try_shutdown()
    return 0 if passed else 1
