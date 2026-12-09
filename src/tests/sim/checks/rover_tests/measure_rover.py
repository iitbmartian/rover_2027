"""Drive the rover through one scripted manoeuvre and report what it did.

This is the harness behind docs/rover_gazebo_verification.md. Each run launches nothing itself:
point it at an already-running simulation, name a test, and it commands the rover, records
odometry and joint states, and prints a one-line JSON summary.

    ros2 run rover_tests measure_rover.py --test forward --duration 5

Tests

    settle      no command; how far does it wander while it beds in
    forward     straight ahead; distance, lateral drift, yaw drift
    arc_left    arc at the tightest radius; degrees of turn
    arc_right   the mirror of it
    reverse_arc wheels turned, driving backwards; a car turns the other way
    crab        sideways without changing heading
    spot        spin in place; degrees turned and how far the body slid
    explicit    aim the wheels at --aim degrees, then drive; does the body actually
                travel along them, and does the heading hold
    obstacle    drive straight over whatever the world puts in the way

Every test also reports chassis roll and pitch, the free rocker's travel, and the
residual of each suspension constraint, so a run says not only where the rover went
but whether the suspension stayed together on the way.
"""

import argparse
import json
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.node import Node
from rover_node_kit.node.qos import LATCHED
from rover_node_kit.node.topic_names import STEER_AIM, STEER_MODE
from rover_test_utils.estop import EstopRelease
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String

ROCKERS = ("FLS_joint", "BLS_joint", "BRS_joint", "FRS_joint")


# The constraints the suspension is meant to satisfy, as (a, b, ratio) meaning
# a - ratio * b should stay at zero. Mirrors rover_description's rover_kinematics.yaml.
CONSTRAINTS = (
    ("BLS_joint", "FLS_joint", -0.577165),
    ("BRS_joint", "FRS_joint", -0.572734),
    ("BLS_joint", "BRS_joint", -1.0),
)


def rpy(q):
    """Roll, pitch, yaw from a quaternion."""
    sr = 2.0 * (q.w * q.x + q.y * q.z)
    cr = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
    sp = 2.0 * (q.w * q.y - q.z * q.x)
    sp = max(-1.0, min(1.0, sp))
    sy = 2.0 * (q.w * q.z + q.x * q.y)
    cy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(sr, cr), math.asin(sp), math.atan2(sy, cy)


def degrees_mean(samples, get):
    return round(math.degrees(sum(get(x) for x in samples) / len(samples)), 3)


def path_figures(samples, start):
    """Forward and sideways in the start heading, and the yaw turned in total."""
    end = samples[-1]
    dx, dy = end["x"] - start["x"], end["y"] - start["y"]
    c, sn = math.cos(start["yaw"]), math.sin(start["yaw"])
    yaw, prev = 0.0, start["yaw"]
    for sample in samples:  # accumulate, so turns past 180 degrees count
        d = sample["yaw"] - prev
        yaw += math.atan2(math.sin(d), math.cos(d))
        prev = sample["yaw"]
    return c * dx + sn * dy, -sn * dx + c * dy, math.hypot(dx, dy), yaw


def residual(sample, a, b, ratio):
    ra, rb = sample["rockers"][a], sample["rockers"][b]
    return abs(ra - ratio * rb) if ra == ra and rb == rb else 0.0


def suspension_figures(samples, tail):
    """Peak residual is dominated by the drop at spawn, so the settled one is reported too."""
    worst, settled = {}, {}
    for a, b, ratio in CONSTRAINTS:
        key = f"{a}-{ratio:+.4f}x{b}"
        worst[key] = round(math.degrees(max(residual(x, a, b, ratio) for x in samples)), 3)
        mean = sum(residual(x, a, b, ratio) for x in tail) / len(tail)
        settled[key] = round(math.degrees(mean), 3)
    present = [j for j in ROCKERS if samples[0]["rockers"][j] == samples[0]["rockers"][j]]
    travel = {}
    for j in present:
        values = [x["rockers"][j] for x in samples]
        travel[j] = round(math.degrees(max(values) - min(values)), 3)
    return {
        "rocker_travel_deg": travel,
        "worst_constraint_residual_deg": worst,
        "settled_constraint_residual_deg": settled,
        "settled_rocker_deg": {
            j: degrees_mean(tail, lambda x, j=j: x["rockers"][j]) for j in present
        },
    }


def attitude_figures(samples, tail):
    return {
        "peak_speed_mps": round(max(x["speed"] for x in samples), 4),
        "peak_roll_deg": round(max(abs(math.degrees(x["roll"])) for x in samples), 3),
        "peak_pitch_deg": round(max(abs(math.degrees(x["pitch"])) for x in samples), 3),
        "peak_tilt_deg": round(
            max(math.degrees(math.hypot(x["roll"], x["pitch"])) for x in samples), 3
        ),
        "peak_z_m": round(max(x["z"] for x in samples), 4),
        "min_z_m": round(min(x["z"] for x in samples), 4),
        "settled_z_m": round(sum(x["z"] for x in tail) / len(tail), 4),
        "settled_roll_deg": degrees_mean(tail, lambda x: x["roll"]),
        "settled_pitch_deg": degrees_mean(tail, lambda x: x["pitch"]),
    }


def aim_figures(forward, lateral, aim_commanded_deg, aim_at_start):
    """Where the body went against where the wheels pointed, positive to the left."""
    track = math.atan2(lateral, forward)
    error = track - aim_at_start
    return {
        "aim_commanded_deg": round(aim_commanded_deg, 2),
        "aim_reached_deg": round(math.degrees(aim_at_start), 2),
        "track_angle_deg": round(math.degrees(track), 2),
        "track_error_deg": round(math.degrees(math.atan2(math.sin(error), math.cos(error))), 2),
    }


class Measure(Node):
    def __init__(self, args):
        super().__init__("measure_rover")
        self.args = args
        self.odom = None
        self.joints = {}
        self.samples = []
        self.aim = None  # rad, echoed by swerve_kinematics in explicit mode
        self.aim_at_start = 0.0  # rad, what the aim actually was when driving began
        self.create_subscription(Float64, STEER_AIM, self.on_aim, 10)
        self.create_subscription(Odometry, "odom", self.on_odom, 20)
        self.create_subscription(JointState, "gz/joint_states", self.on_joints, 20)
        self.cmd = self.create_publisher(TwistStamped, "cmd_vel", 10)
        self.mode = self.create_publisher(String, STEER_MODE, LATCHED)
        self.release = EstopRelease(self)

    def on_aim(self, msg):
        self.aim = msg.data

    def on_odom(self, msg):
        self.odom = msg

    def on_joints(self, msg):
        for i, n in enumerate(msg.name):
            if i < len(msg.position):
                self.joints[n] = msg.position[i]

    # -- helpers ----------------------------------------------------------
    def send(self, twist):
        """Publish on cmd_vel stamped, the type the drive stack subscribes to."""
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_footprint"
        msg.twist = twist
        self.cmd.publish(msg)

    def spin(self, seconds, twist=None):
        end = time.time() + seconds
        while time.time() < end and rclpy.ok():
            if twist is not None:
                self.send(twist)
            rclpy.spin_once(self, timeout_sec=0.02)
            self.record()

    def record(self):
        if self.odom is None:
            return
        p = self.odom.pose.pose.position
        r, pi, y = rpy(self.odom.pose.pose.orientation)
        v = self.odom.twist.twist.linear
        self.samples.append(
            {
                "x": p.x,
                "y": p.y,
                "z": p.z,
                "roll": r,
                "pitch": pi,
                "yaw": y,
                "speed": math.hypot(v.x, v.y),
                "rockers": {j: self.joints.get(j, float("nan")) for j in ROCKERS},
            }
        )

    def wait_ready(self, timeout=30.0):
        end = time.time() + timeout
        while time.time() < end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.odom is not None and self.joints:
                return True
        return False

    def release_estop(self, timeout=30.0):
        """The rover starts stopped. Asked once, a later stop stays."""
        end = time.time() + timeout
        while time.time() < end and rclpy.ok():
            if self.release.step():
                return True
            rclpy.spin_once(self, timeout_sec=0.05)
        return False

    def set_coupling_gains(self, stiffness, damping):
        """None once every gain given is applied, else why not."""
        if stiffness is None and damping is None:
            return None
        cli = self.create_client(SetParameters, "rocker_coupling_controller/set_parameters")
        if not cli.wait_for_service(timeout_sec=5.0):
            return "no rocker_coupling_controller; coupling gains not set"
        req = SetParameters.Request()
        req.parameters = [
            Parameter(
                name=n,
                value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=float(v)),
            )
            for n, v in (("stiffness", stiffness), ("damping", damping))
            if v is not None
        ]
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        if not fut.done() or fut.result() is None:
            return "no answer from rocker_coupling_controller; coupling gains unknown"
        refused = [r.reason for r in fut.result().results if not r.successful]
        return f"coupling gains rejected: {'; '.join(refused)}" if refused else None

    # -- the manoeuvres ---------------------------------------------------
    def run(self):
        a = self.args
        if not self.wait_ready():
            print(json.dumps({"error": "no odometry or joint states"}))
            return 1

        error = self.set_coupling_gains(a.coupling_stiffness, a.coupling_damping)
        if error:  # a run with other gains than asked for would mislead
            print(json.dumps({"error": error}))
            return 1

        if not self.release_estop():
            print(json.dumps({"error": "the e-stop was not released"}))
            return 1

        # Let it bed in before anything is commanded, so settling is not counted
        # against the manoeuvre.
        self.spin(a.settle)
        self.samples.clear()
        self.record()
        start = dict(self.samples[0])

        if a.test == "explicit":
            return self.run_explicit()

        manoeuvre = self.manoeuvre(a)
        if manoeuvre is None:
            print(json.dumps({"error": f"unknown test {a.test}"}))
            return 1
        mode, t = manoeuvre

        self.mode.publish(String(data=mode))
        self.spin(0.5)
        self.spin(a.duration, t)
        self.send(Twist())
        self.spin(0.5)

        return self.summarise(start, mode)

    @staticmethod
    def manoeuvre(a):
        """(steering mode, Twist) of the named test, or None for an unknown name."""
        t = Twist()
        mode = "ackermann"
        if a.test == "settle":
            pass
        elif a.test == "forward":
            t.linear.x = a.speed
        elif a.test == "arc_left":
            t.linear.x, t.angular.z = a.speed, a.yaw_rate
        elif a.test == "arc_right":
            t.linear.x, t.angular.z = a.speed, -a.yaw_rate
        elif a.test == "reverse_arc":
            t.linear.x, t.angular.z = -a.speed, -a.yaw_rate
        elif a.test == "crab":
            mode, t.linear.y = "crab", -a.speed  # slide right
        elif a.test == "spot":
            mode, t.angular.z = "spot", -a.yaw_rate  # spin clockwise
        elif a.test == "obstacle":
            t.linear.x = a.speed
        else:
            return None
        return mode, t

    def run_explicit(self):
        """Aim the wheels, then drive along them, and see whether the rover agrees.

        This is the only test that needs two phases, because explicit mode separates aiming
        from driving. The wheels are swept first with the drive at zero, and the start pose
        is taken again afterwards, so whatever the steering scrubs on its way round is not
        counted against the run.
        """
        a = self.args
        mode = "explicit"
        self.mode.publish(String(data=mode))

        # Entering the mode sweeps the wheels to straight ahead. Publish nothing while
        # that runs, so the command timeout leaves the sweep alone to finish.
        self.spin(1.5)
        if self.aim is None:
            print(json.dumps({"error": "no mobility/steer_aim; is swerve_kinematics running?"}))
            return 1

        if not self.sweep_aim(math.radians(a.aim)):
            print(
                json.dumps(
                    {
                        "error": f"aim stalled at {math.degrees(self.aim):.1f} deg, "
                        f"wanted {a.aim:.1f}; check explicit_max_steer_angle"
                    }
                )
            )
            return 1
        self.aim_at_start = self.aim

        # Start the measurement here, with the wheels already pointed.
        self.samples.clear()
        self.record()
        start = dict(self.samples[0])

        t = Twist()
        t.linear.x = a.speed
        self.spin(a.duration, t)
        self.send(Twist())
        self.spin(0.5)

        return self.summarise(start, mode)

    def sweep_aim(self, target, tol=0.01, timeout=60.0):
        """Hold a steering rate until the echoed aim reaches target. True if it got there.

        Driving the rate against the node's own echo rather than timing the sweep means
        the test lands on the angle the node actually reached, clamp and all.
        """
        end = time.time() + timeout
        t = Twist()
        stalled_since, last = time.time(), self.aim
        while time.time() < end and rclpy.ok():
            err = target - self.aim
            if abs(err) < tol:
                self.send(Twist())
                self.spin(0.5)
                return True
            t.angular.z = math.copysign(self.args.steer_rate, err)
            self.send(t)
            rclpy.spin_once(self, timeout_sec=0.02)
            # The aim stops moving once it hits the node's clamp. Give up rather than
            # pushing at it for the full timeout.
            if abs(self.aim - last) > 1e-4:
                stalled_since, last = time.time(), self.aim
            elif time.time() - stalled_since > 2.0:
                break
        self.send(Twist())
        return False

    def summarise(self, start, mode):
        samples = self.samples
        tail = samples[-max(1, len(samples) // 10) :]
        forward, lateral, distance, yaw = path_figures(samples, start)
        out = {
            "test": self.args.test,
            "mode": mode,
            "duration_s": self.args.duration,
            "forward_m": round(forward, 4),
            "lateral_m": round(lateral, 4),
            "distance_m": round(distance, 4),
            "yaw_deg": round(math.degrees(yaw), 2),
            **attitude_figures(samples, tail),
            **suspension_figures(samples, tail),
            "samples": len(samples),
        }
        if mode == "explicit":
            out.update(aim_figures(forward, lateral, self.args.aim, self.aim_at_start))
        print(json.dumps(out))
        return 0


def main():
    argv = rclpy.utilities.remove_ros_args(sys.argv)
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("--test", required=True)
    ap.add_argument("--duration", type=float, default=5.0)
    ap.add_argument("--settle", type=float, default=3.0)
    ap.add_argument("--speed", type=float, default=1.0)
    ap.add_argument("--yaw-rate", type=float, default=1.0)
    ap.add_argument(
        "--aim",
        type=float,
        default=45.0,
        help="explicit test: degrees to point the wheels at before driving. "
        "Positive is left. Clamped by the node's explicit_max_steer_angle",
    )
    ap.add_argument(
        "--steer-rate",
        type=float,
        default=0.5,
        help="explicit test: rad/s to sweep the aim at. Faster than the "
        "teleop's 0.2618 so the test is not all waiting, and under the "
        "node's explicit_max_steer_rate ceiling",
    )
    ap.add_argument(
        "--coupling-damping",
        type=float,
        default=None,
        help="set with --coupling-stiffness; zero both to switch the "
        "suspension coupling off entirely",
    )
    ap.add_argument(
        "--coupling-stiffness",
        type=float,
        default=None,
        help="override the coupling controller's stiffness first; 0 turns the "
        "suspension coupling off, for a before-and-after comparison",
    )
    a = ap.parse_args(argv[1:])

    rclpy.init()
    node = Measure(a)
    try:
        code = node.run()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return code


if __name__ == "__main__":
    sys.exit(main())
