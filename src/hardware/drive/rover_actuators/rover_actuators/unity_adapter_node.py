"""The Unity adapter of the drive stack: Unity joint states to feedback, efforts to Unity.

Unity sends the eight joints as unity/joint_states (steering angle positive to the left, wheel speed
positive forward, rad and rad/s), so no joint needs a sign. What goes back depends on who runs the
wheel loops:

    publish_effort true    the loops run in ROS: unity/effort_cmd carries the eight efforts
    publish_effort false   the loops run in Unity (setpoint mode) or Unity follows cmd_vel (twist
                           mode), so nothing is sent here

The effort array is [steer fl fr bl br, drive fl fr bl br] in command_order, rescaled with deadband
and max_duty like on every other target.

Unity's IMU and ground truth (unity/imu, unity/odom) go out as imu/data and odom with the ROS time.

lockstep true (rover_bringup mobility.launch.py lockstep:=true): Unity steps its physics only when
answered. This node then publishes /clock from Unity's physics time, puts the rover's link between
Unity and the controller (link.*, link_emulator.py) and answers on unity/step_cmd (lockstep.py).
Stamps are Unity's physics time then, also on imu/data and odom.
"""

import math
import time
from dataclasses import asdict

from builtin_interfaces.msg import Time
from nav_msgs.msg import Odometry
from rclpy.time import Time as RosTime
from rosgraph_msgs.msg import Clock
from rover_drive_adapter.adapter_node import AdapterNode
from rover_drive_adapter.joints.joint_names import DRIVE_JOINTS, JOINTS, STEER_JOINTS
from rover_msgs.msg import WheelFeedback
from rover_node_kit.node.parameters import NodeParameters
from rover_node_kit.node.runner import NodeProcess
from rover_node_kit.safety.freshness import Freshness
from rover_node_kit.values.wheels import WHEELS, WheelOrder
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64MultiArray

from rover_actuators.link_emulator import LinkConfig, LinkEmulator
from rover_actuators.lockstep import Lockstep


def finite_message(value):
    """Every float in a message part (nested messages and arrays) is finite."""
    if isinstance(value, float):
        return math.isfinite(value)
    if hasattr(value, "get_fields_and_field_types"):
        return all(finite_message(getattr(value, f)) for f in value.get_fields_and_field_types())
    if hasattr(value, "__len__") and not isinstance(value, str):
        return all(finite_message(float(v)) for v in value)
    return True


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def time_msg(t):
    sec = int(math.floor(t))
    return Time(sec=sec, nanosec=min(999999999, int(round((t - sec) * 1e9))))


def rclpy_time(t):
    return RosTime(nanoseconds=int(round(t * 1e9)))


class UnityAdapterNode(AdapterNode):
    SOURCE = WheelFeedback.SOURCE_UNITY

    def __init__(self, **node_kwargs):
        super().__init__(
            "unity_adapter",
            default_rate=100.0,
            feedback_topic="unity/joint_states",
            **node_kwargs,
        )
        self.publish_effort = bool(NodeParameters.read(self, "publish_effort", True))
        self.order = WheelOrder.check(
            NodeParameters.read(self, "command_order", list(WHEELS)), "command_order"
        )
        self.effort_pub = self.create_publisher(
            Float64MultiArray, NodeParameters.read(self, "effort_topic", "unity/effort_cmd"), 10
        )
        self.lockstep = None
        self._init_lockstep()
        self.sensor_pubs = []
        self.relay(Imu, "imu", "unity/imu", "imu/data", ("angular_velocity", "linear_acceleration"))
        self.relay(Odometry, "odom", "unity/odom", "odom", ("pose", "twist"))
        self.linked = False
        if self.lockstep is None:
            self.start_joint_state_ingest()
            self.create_timer(1.0 / self.rate, self.step)
        self.create_timer(1.0, self.report_link)

    def relay(self, kind, name, source, target, checked):
        """Unity's own sensors, stamped here with the ROS time like the joint states: Unity's
        stamps are its physics time and it sends no clock. A message with a value that is not
        finite is dropped."""
        source = NodeParameters.read(self, f"{name}_topic_in", source)
        target = NodeParameters.read(self, f"{name}_topic_out", target)
        pub = self.create_publisher(kind, target, 50)
        self.sensor_pubs.append(pub)

        def forward(msg):
            if not all(finite_message(getattr(msg, field)) for field in checked):
                self.get_logger().warn(
                    f"{source}: dropped a value that is not finite", throttle_duration_sec=5.0
                )
                return
            if self.lockstep is None:  # in lockstep Unity's stamps are the clock
                msg.header.stamp = self.get_clock().now().to_msg()
            pub.publish(msg)

        self.create_subscription(kind, source, forward, 50)

    # -- lockstep --------------------------------------------------------------
    def _init_lockstep(self):
        wanted = bool(NodeParameters.read(self, "lockstep", False))
        step_topic = NodeParameters.read(self, "step_topic", "unity/step_cmd")
        physics_dt = float(
            NodeParameters.read(self, "physics_dt", 0.005)
        )  # RoverSolverSettings: 200 Hz
        max_step = float(NodeParameters.read(self, "max_step", 0.01))
        reply_timeout = float(NodeParameters.read(self, "reply_timeout", 0.2))
        link = {
            k: NodeParameters.read(self, f"link.{k}", v) for k, v in asdict(LinkConfig()).items()
        }
        if not wanted:
            return
        if not self.publish_effort:
            raise ValueError("parameter lockstep needs publish_effort: the loops run in ROS")
        if not 0.0 < physics_dt <= max_step or reply_timeout <= 0.0:
            raise ValueError("lockstep needs 0 < physics_dt <= max_step and reply_timeout > 0")
        emulator = LinkEmulator(
            LinkConfig.from_dict(link), STEER_JOINTS, DRIVE_JOINTS, tol=0.5 * physics_dt
        )
        self.lockstep = Lockstep(emulator, self.effort_timeout, physics_dt, max_step, reply_timeout)
        self.step_pub = self.create_publisher(Float64MultiArray, step_topic, 10)
        self.clock_pub = self.create_publisher(Clock, "clock", 10)
        self.create_subscription(
            JointState,
            NodeParameters.read(self, "feedback_topic", "unity/joint_states"),
            self.on_state,
            50,
        )
        self.create_timer(0.02, lambda: self.answer(self.lockstep.check(time.monotonic())))
        kind = "no delay" if emulator.cfg.is_zero() else "the rover's"
        self.get_logger().info(f"lockstep: /clock is Unity's physics time, link: {kind}, {link}")

    def on_state(self, msg):
        t = seconds(msg.header.stamp)
        if t <= 0.0:
            self.get_logger().error("lockstep needs stamped joint states", once=True)
            return
        if self.lockstep.t is None or t > self.lockstep.t:
            self.clock_pub.publish(Clock(clock=msg.header.stamp))
        pos, vel, angle = {}, {}, {}
        for m in self.maps.values():
            if m.name not in msg.name:
                continue
            i = msg.name.index(m.name)
            self.src_time[m.joint] = self.get_clock().now()
            if i < len(msg.velocity) and math.isfinite(msg.velocity[i]):
                vel[m.joint] = m.rate(msg.velocity[i])
            if i < len(msg.position) and math.isfinite(msg.position[i]):
                if m.is_steer:
                    pos[m.joint] = m.value(msg.position[i])
                else:
                    angle[m.joint] = m.rate(msg.position[i])
        samples, reply = self.lockstep.on_state(t, pos, vel, angle, time.monotonic())
        for sample in samples:
            self.publish_sample(msg.header.stamp, sample)
        self.answer(reply)

    def publish_sample(self, stamp, sample):
        """A sample that has crossed the link: stamped with its arrival, sampled earlier."""
        names = [j for j in JOINTS if j in sample.pos or j in sample.vel]
        self.pos.update(sample.pos)
        self.vel.update(sample.vel)
        self.drive_pos.update(sample.angle)
        self.mark_new(names)
        arrived = self.src_time
        taken = rclpy_time(sample.t_sample)
        self.src_time = dict.fromkeys(names, taken)
        self._publish(stamp, names)
        self.src_time = arrived

    def on_effort(self, msg):
        super().on_effort(msg)
        if self.lockstep is None:
            return
        effort = {j: self.duty(j, self.u.get(j, 0.0)) for j in JOINTS}
        self.applied = effort
        self.answer(self.lockstep.on_command(seconds(msg.header.stamp), effort))

    def answer(self, reply):
        if reply is None:
            return
        t, duration, effort = reply
        data = [
            self.maps[f"{w}_{kind}"].cmd_sign * effort[f"{w}_{kind}"]
            for kind in ("steer", "drive")
            for w in self.order
        ]
        self.step_pub.publish(Float64MultiArray(data=[t, duration, *data]))

    # -- free running ----------------------------------------------------------
    def step(self):
        self.publish_feedback()
        if self.publish_effort:
            self.send(self.current_effort())

    def send(self, effort):
        """The efforts as Unity takes them: steering of the four wheels, then driving."""
        u = {joint: self.duty(joint, value) for joint, value in effort.items()}
        self.applied = dict(u)
        data = [
            self.maps[f"{w}_{kind}"].cmd_sign * u[f"{w}_{kind}"]
            for kind in ("steer", "drive")
            for w in self.order
        ]
        self.effort_pub.publish(Float64MultiArray(data=data))

    def report_link(self):
        """Say whether Unity is talking, so a silent Unity is never a mystery."""
        now = self.get_clock().now()
        up = any(Freshness.fresh(now, t, self.source_timeout) for t in self.src_time.values())
        if up != self.linked:
            self.linked = up
            self.get_logger().info("Unity connected" if up else "Unity joint states stopped")
        if not up:
            self.get_logger().warn(
                "no unity/joint_states: press Play in Unity and check that its ROS settings point "
                "at the endpoint",
                throttle_duration_sec=5.0,
            )

    def stop(self):
        if self.lockstep is not None:
            if self.lockstep.t is not None:  # let Unity step on with no effort
                self.answer((self.lockstep.t, self.lockstep.max_step, dict.fromkeys(JOINTS, 0.0)))
        elif self.publish_effort:
            self.effort_pub.publish(Float64MultiArray(data=[0.0] * (2 * len(self.order))))


def main():
    NodeProcess.run(UnityAdapterNode, on_exit=UnityAdapterNode.stop)
