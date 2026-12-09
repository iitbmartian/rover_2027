"""End-to-end check of an already running simulated autonomy stack.

Checks, in order: the clock runs, the filter publishes odometry, ground truth is there,
a map arrives, map -> odom -> base exists, Nav2 is active, and one NavigateToPose goal
ahead of the rover succeeds. The filter is compared with ground truth while it drives.
Logs go to stderr, one JSON summary goes to stdout, the exit code is 0 only if every
check passed. Starts nothing and stops nothing; it releases the e-stop and moves the rover.

    ros2 run rover_tests autonomy_check.py
    ros2 run rover_tests autonomy_check.py --distance 2.0 --output result.json
"""

import argparse
import bisect
import json
import math
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from rover_test_utils.estop import EstopRelease
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

NAV2_NODES = [
    "controller_server",
    "smoother_server",
    "planner_server",
    "route_server",
    "behavior_server",
    "velocity_smoother",
    "collision_monitor",
    "bt_navigator",
    "waypoint_follower",
]
STATUS = {
    GoalStatus.STATUS_SUCCEEDED: "SUCCEEDED",
    GoalStatus.STATUS_ABORTED: "ABORTED",
    GoalStatus.STATUS_CANCELED: "CANCELED",
}


def parse_args():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--ekf-topic", default="/odometry/filtered")
    p.add_argument("--truth-topic", default="/odom")
    p.add_argument("--map-topic", default="/map")
    p.add_argument("--cmd-vel-topic", default="/cmd_vel_nav")
    p.add_argument("--map-frame", default="map")
    p.add_argument("--odom-frame", default="odom")
    p.add_argument("--base-frame", default="base_footprint")
    p.add_argument("--action", default="/navigate_to_pose")
    p.add_argument("--lifecycle-manager", default="/lifecycle_manager_navigation")
    p.add_argument("--nav-nodes", nargs="+", default=NAV2_NODES)
    p.add_argument("--distance", type=float, default=2.5, help="goal ahead of the rover, m")
    p.add_argument("--lateral", type=float, default=0.0, help="goal to the left, m")
    p.add_argument("--startup-timeout", type=float, default=180.0, help="wall seconds")
    p.add_argument("--goal-timeout", type=float, default=240.0, help="wall seconds")
    p.add_argument("--min-ekf-rate", type=float, default=20.0, help="Hz in sim time")
    p.add_argument("--min-known-cells", type=int, default=2000)
    p.add_argument("--max-ekf-error", type=float, default=0.5, help="m")
    p.add_argument("--max-goal-error", type=float, default=0.5, help="m, by ground truth")
    p.add_argument("--output", help="also write the JSON to this file")
    return p.parse_args()


def log(text):
    print(f"[autonomy] {text}", file=sys.stderr, flush=True)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def compose(a, b):
    """SE2: pose b expressed in the frame of pose a."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


def distance(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def rounded(value, digits=3):
    return None if value is None else round(value, digits)


class E2E(Node):
    def __init__(self, args):
        super().__init__(
            "autonomy_check", parameter_overrides=[Parameter("use_sim_time", value=True)]
        )
        self.args = args
        self.truth = []  # (stamp, (x, y, yaw))
        self.ekf = []
        self.ekf_frames = None
        self.bad_ekf = 0
        self.map = None
        self.recoveries = 0
        self.create_subscription(Odometry, args.truth_topic, self.on_truth, qos_profile_sensor_data)
        self.create_subscription(Odometry, args.ekf_topic, self.on_ekf, qos_profile_sensor_data)
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(OccupancyGrid, args.map_topic, self.on_map, latched)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.navigator = ActionClient(self, NavigateToPose, args.action)
        self.release = EstopRelease(self)

    @staticmethod
    def pose2d(msg):
        p = msg.pose.pose
        return (p.position.x, p.position.y, yaw_of(p.orientation))

    def on_truth(self, msg):
        self.truth.append((seconds(msg.header.stamp), self.pose2d(msg)))

    def on_ekf(self, msg):
        pose = self.pose2d(msg)
        if not all(math.isfinite(v) for v in pose):
            self.bad_ekf += 1
            return
        self.ekf_frames = (msg.header.frame_id, msg.child_frame_id)
        self.ekf.append((seconds(msg.header.stamp), pose))

    def on_map(self, msg):
        self.map = msg

    def sim_now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def wait(self, condition, timeout):
        end = time.monotonic() + timeout
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            value = condition()
            if value:
                return value
            if time.monotonic() > end:
                return None
        return None

    def spin_sim(self, duration):
        start = self.sim_now()
        self.wait(lambda: self.sim_now() - start >= duration, 10 * duration + 10)

    def call(self, srv_type, name, timeout=5.0):
        client = self.create_client(srv_type, name)
        try:
            if not client.wait_for_service(timeout_sec=timeout):
                return None
            future = client.call_async(srv_type.Request())
            self.wait(future.done, timeout)
            return future.result() if future.done() else None
        finally:
            self.destroy_client(client)

    def lookup(self, parent, child):
        try:
            t = self.tf.lookup_transform(parent, child, Time()).transform
        except TransformException:
            return None
        return (t.translation.x, t.translation.y, yaw_of(t.rotation))

    def nav_states(self):
        states = {}
        for name in self.args.nav_nodes:
            reply = self.call(GetState, f"/{name.lstrip('/')}/get_state")
            states[name] = reply.current_state.label if reply else "unavailable"
        return states

    def nav_active(self):
        reply = self.call(Trigger, f"{self.args.lifecycle_manager}/is_active")
        return bool(reply and reply.success)

    def truth_at(self, stamp):
        i = bisect.bisect_left(self.truth, stamp, key=lambda item: item[0])
        near = self.truth[max(0, i - 1) : i + 1]
        if not near:
            return None
        best = min(near, key=lambda item: abs(item[0] - stamp))
        return best[1] if abs(best[0] - stamp) < 0.05 else None

    def ekf_errors(self):
        """Position and yaw error per filter sample, both aligned at the first matched pair."""
        align, errors = None, []
        for stamp, pose in self.ekf:
            truth = self.truth_at(stamp)
            if truth is None:
                continue
            if align is None:
                align = compose(truth, inverse(pose))
            moved = compose(align, pose)
            errors.append((distance(moved, truth), abs(wrap(moved[2] - truth[2]))))
        return errors

    def send_goal(self, goal_pose):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = self.args.map_frame
        goal.pose.pose.position.x = goal_pose[0]
        goal.pose.pose.position.y = goal_pose[1]
        goal.pose.pose.orientation.z = math.sin(goal_pose[2] / 2)
        goal.pose.pose.orientation.w = math.cos(goal_pose[2] / 2)

        def feedback(msg):
            self.recoveries = msg.feedback.number_of_recoveries

        sent = self.navigator.send_goal_async(goal, feedback_callback=feedback)
        if not self.wait(sent.done, 30.0) or not sent.result().accepted:
            return "REJECTED", None
        handle = sent.result()
        result = handle.get_result_async()
        if not self.wait(result.done, self.args.goal_timeout):
            cancel = handle.cancel_goal_async()
            self.wait(cancel.done, 10.0)
            return "TIMEOUT", None
        reply = result.result()
        code = getattr(reply.result, "error_code", None)
        return STATUS.get(reply.status, str(reply.status)), code


def check_filter(node, args, check, left):
    """False when there is nothing more to check."""
    log("waiting for the clock, ground truth and the filter")
    node.wait(lambda: node.sim_now() > 0, left())
    if not check("clock", node.sim_now() > 0, f"sim time {node.sim_now():.1f} s"):
        return False
    node.wait(lambda: node.truth and node.ekf, left())
    check("ground_truth", node.truth, f"{len(node.truth)} messages on {args.truth_topic}")
    if not check("ekf_published", node.ekf, f"{len(node.ekf)} messages on {args.ekf_topic}"):
        return False
    first = len(node.ekf)
    node.spin_sim(3.0)
    window = node.ekf[first:]
    span = window[-1][0] - window[0][0] if len(window) > 1 else 0.0
    rate = (len(window) - 1) / span if span > 0 else 0.0
    publishers = node.count_publishers(args.ekf_topic)
    check(
        "ekf_healthy",
        rate >= args.min_ekf_rate
        and publishers == 1
        and node.bad_ekf == 0
        and node.ekf_frames == (args.odom_frame, args.base_frame),
        f"{rate:.1f} Hz, {publishers} publisher(s), frames {node.ekf_frames}, "
        f"{node.bad_ekf} non-finite",
    )
    return True


def check_map(node, args, summary, check, left):
    log("waiting for the map and the transforms")
    node.wait(lambda: node.map, left())
    if node.map:
        info = node.map.info
        known = sum(1 for c in node.map.data if c >= 0)
        summary["map"] = {
            "width": info.width,
            "height": info.height,
            "resolution": rounded(info.resolution),
            "known_cells": known,
            "occupied_cells": sum(1 for c in node.map.data if c >= 50),
        }
    check(
        "map",
        node.map
        and summary["map"]["known_cells"] >= args.min_known_cells
        and node.map.header.frame_id == args.map_frame,
        summary.get("map", "no map received"),
    )
    for name, parent, child in (
        ("tf_map_odom", args.map_frame, args.odom_frame),
        ("tf_odom_base", args.odom_frame, args.base_frame),
    ):
        pose = node.wait(lambda p=parent, c=child: node.lookup(p, c), left())
        check(name, pose, f"{parent} -> {child}: {pose and [round(v, 3) for v in pose]}")


def run(node, args, summary):
    checks = summary["checks"]
    deadline = time.monotonic() + args.startup_timeout

    def left():
        return max(1.0, deadline - time.monotonic())

    def check(name, passed, detail):
        checks[name] = {"passed": bool(passed), "detail": detail}
        log(f"{'PASS' if passed else 'FAIL'} {name}: {detail}")
        return bool(passed)

    if not check_filter(node, args, check, left):
        return
    check_map(node, args, summary, check, left)

    log("waiting for Nav2 to become active")
    active = node.wait(node.nav_active, left())
    states = node.nav_states()
    wrong = {k: v for k, v in states.items() if v != "active"}
    if not check("nav2_active", active and not wrong, wrong or f"{len(states)} nodes active"):
        return
    if not node.navigator.wait_for_server(timeout_sec=left()):
        check("goal", False, f"no action server {args.action}")
        return
    sources = node.get_publishers_info_by_topic(args.cmd_vel_topic)
    summary["cmd_vel_publishers"] = sorted(i.node_name for i in sources)

    released = node.wait(node.release.step, left())  # asked once, a later stop stays
    if not check("estop_released", released, "released" if released else "still stopped"):
        return
    node.spin_sim(2.0)
    start_map = node.lookup(args.map_frame, args.base_frame)
    if not start_map or not node.truth:
        check("goal", False, "no pose to place the goal from")
        return
    start_truth = node.truth[-1][1]
    offset = (args.distance, args.lateral, 0.0)
    goal_map = compose(start_map, offset)
    goal_truth = compose(start_truth, offset)
    log(f"goal in {args.map_frame}: x {goal_map[0]:.2f}, y {goal_map[1]:.2f}")

    sim_start, wall_start = node.sim_now(), time.monotonic()
    status, code = node.send_goal(goal_map)
    sim_taken, wall_taken = node.sim_now() - sim_start, time.monotonic() - wall_start
    node.spin_sim(2.0)

    end_map = node.lookup(args.map_frame, args.base_frame)
    end_truth = node.truth[-1][1]
    driven = distance(start_truth, end_truth)
    final_truth = distance(end_truth, goal_truth)
    summary["goal"] = {
        "result": status,
        "error_code": code,
        "recoveries": node.recoveries,
        "final_distance_truth_m": rounded(final_truth),
        "final_distance_map_m": rounded(end_map and distance(end_map, goal_map)),
        "driven_m": rounded(driven),
        "time_sim_s": rounded(sim_taken, 1),
        "time_wall_s": rounded(wall_taken, 1),
    }
    if end_map:
        # where SLAM says the rover is, against where it is, both relative to the start
        slam = compose(inverse(start_map), end_map)
        truth = compose(inverse(start_truth), end_truth)
        summary["goal"]["localisation_error_m"] = rounded(distance(slam, truth))
    check(
        "goal",
        status == "SUCCEEDED" and final_truth <= args.max_goal_error,
        f"{status}, {final_truth:.2f} m from the goal after {sim_taken:.1f} sim s",
    )

    errors = node.ekf_errors()
    if errors:
        position = [e[0] for e in errors]
        summary["ekf_error"] = {
            "samples": len(errors),
            "final_m": rounded(position[-1]),
            "max_m": rounded(max(position)),
            "rms_m": rounded(math.sqrt(sum(e * e for e in position) / len(position))),
            "final_yaw_deg": rounded(math.degrees(errors[-1][1]), 2),
        }
    check(
        "ekf_tracks_truth",
        errors and driven > 0.5 and summary["ekf_error"]["max_m"] <= args.max_ekf_error,
        summary.get("ekf_error", "no matched samples"),
    )


def main():
    args = parse_args()
    rclpy.init()
    node = E2E(args)
    summary = {"passed": False, "checks": {}}
    wall_start = time.monotonic()
    try:
        run(node, args, summary)
    except KeyboardInterrupt:
        log("interrupted")
    finally:
        expected = {
            "clock",
            "ekf_healthy",
            "map",
            "tf_map_odom",
            "tf_odom_base",
            "nav2_active",
            "goal",
            "ekf_tracks_truth",
        }
        checks = summary["checks"]
        summary["passed"] = expected <= set(checks) and all(c["passed"] for c in checks.values())
        summary["not_run"] = sorted(expected - set(checks))
        summary["total_wall_s"] = rounded(time.monotonic() - wall_start, 1)
        text = json.dumps(summary, indent=2)
        print(text, flush=True)
        if args.output:
            with open(args.output, "w") as handle:
                handle.write(text + "\n")
        node.destroy_node()
        rclpy.try_shutdown()
    return 0 if summary["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
