"""The feedback half of every drive adapter: measurements in, wheel feedback out.

    the target's sensors  --ingest-->  mobility/wheel_feedback and mobility/joint_states

A joint is mapped by the parameters joints.<joint>.*:
    name      its name in the target's JointState
    topic     the topic that carries it, default feedback_topic
    sign, scale, offset    value = sign * scale * raw + offset (offset: steering only)
    field     the JointState field with the main value

The command half (effort in, actuators out) is rover_actuators.adapter. On the real rover the two
halves are two nodes, drive_sensor and rover_actuators' drive_actuator.
"""

import math

from rclpy.node import Node
from rover_msgs.msg import WheelFeedback, WheelModuleState
from rover_ros_utils.ages import fresh
from rover_ros_utils.feedback import make_wheel_feedback
from rover_ros_utils.params import OVERRIDABLE, group, guard_parameters, param
from rover_ros_utils.rover_config import plausible_limits
from rover_ros_utils.topics import (
    JOINT_STATES,
    JOINTS,
    WHEEL_FEEDBACK,
    make_joint_state,
)
from rover_ros_utils.wheels import WHEELS
from sensor_msgs.msg import JointState


class JointMap:
    def __init__(self, joint, name, topic, sign=1.0, scale=1.0, offset=0.0, field=None):
        self.joint = joint
        self.is_steer = joint.endswith("_steer")
        self.name, self.topic = name, topic
        self.sign, self.scale, self.offset = float(sign), float(scale), float(offset)
        self.field = field or ("position" if self.is_steer else "velocity")

    def value(self, raw):
        return self.sign * self.scale * raw + (self.offset if self.is_steer else 0.0)

    def rate(self, raw):
        return self.sign * self.scale * raw


class FeedbackNode(Node):
    """Subclasses fill the feedback state, then call publish_feedback.

    pos, vel     steering angle, and every joint's rate
    drive_pos    accumulated wheel angle of the drive joints
    var          variance of a steering angle or a drive speed
    applied      the effort last sent to the actuator
    src_time     when each joint last had a source sample
    """

    SOURCE = WheelFeedback.SOURCE_UNKNOWN
    # keys of joints.<joint> that belong to the command half: kept in joint_extra for it
    COMMAND_JOINT_KEYS = ()

    def __init__(
        self,
        name,
        default_rate=100.0,
        joint_defaults=None,
        feedback_topic="joint_states",
        **node_kwargs,
    ):
        super().__init__(name, **OVERRIDABLE, **node_kwargs)
        limits = plausible_limits()  # rover_description/config/rover_motors.yaml
        self.max_angle, self.max_speed = limits["max_joint_angle"], limits["max_joint_speed"]
        self.rate = float(param(self, "update_rate", default_rate))
        # a joint silent this long is not published, so the controller stops instead of
        # being fed a frozen value
        self.source_timeout = float(param(self, "source_timeout", 0.15))
        guard_parameters(
            self,
            ["update_rate", "source_timeout"],
            positive=("update_rate", "source_timeout"),
            fixed=("update_rate", "source_timeout"),
        )
        default_topic = param(self, "feedback_topic", feedback_topic)
        self.maps, self.joint_extra = {}, {}
        for joint in JOINTS:
            settings = {"name": joint, "topic": default_topic}
            settings.update((joint_defaults or {}).get(joint, {}))
            settings.update(group(self, f"joints.{joint}"))
            self.joint_extra[joint] = {
                k: settings.pop(k) for k in self.COMMAND_JOINT_KEYS if k in settings
            }
            for key in ("sign", "scale", "offset"):
                if key in settings and not math.isfinite(float(settings[key])):
                    raise ValueError(f"parameter joints.{joint}.{key} must be a finite number")
            self.maps[joint] = JointMap(joint, **settings)
        self.pos, self.vel, self.drive_pos = {}, {}, {}
        self.var, self.applied, self.src_time = {}, {}, {}
        self.new_joints = set()
        self.mod_seq = dict.fromkeys(WHEELS, 0)
        self.fb_seq = 0
        # publish only when the source sent something new, instead of at the adapter rate
        self.publish_on_new_data = bool(param(self, "publish_on_new_data", False))
        self.new_data = False
        self._silent = set()
        self.joint_pub = self.create_publisher(JointState, JOINT_STATES, 10)
        self.feedback_pub = self.create_publisher(WheelFeedback, WHEEL_FEEDBACK, 10)

    def start_joint_state_ingest(self, qos=10):
        topics = sorted({m.topic for m in self.maps.values()})
        for topic in topics:
            self.create_subscription(JointState, topic, lambda m, t=topic: self.ingest(t, m), qos)
        self.get_logger().info(f"feedback from {topics}")

    def ingest(self, topic, msg):
        index = {n: i for i, n in enumerate(msg.name)}
        now = self.get_clock().now()
        got = []

        def take(out, joint, values, i, convert, limit):
            """Store the mapped value, unless it is missing, not finite or implausible."""
            if i >= len(values):
                return False
            value = convert(values[i])
            if not abs(value) <= limit:  # also NaN
                if not math.isnan(value):
                    self.get_logger().warn(
                        f"{joint}: implausible source value {value:g} dropped",
                        throttle_duration_sec=5.0,
                    )
                return False
            out[joint] = value
            return True

        for m in self.maps.values():
            if m.topic != topic or m.name not in index:
                continue
            i = index[m.name]
            if m.is_steer:
                main = (self.pos, m.joint, getattr(msg, m.field), i, m.value, self.max_angle)
            else:
                main = (self.vel, m.joint, getattr(msg, m.field), i, m.rate, self.max_speed)
            if take(*main):
                self.src_time[m.joint] = now
                self.new_data = True
                got.append(m.joint)
            if not m.is_steer and m.field == "velocity":
                take(self.drive_pos, m.joint, msg.position, i, m.rate, self.max_angle)
            if m.is_steer and m.field == "position":
                take(self.vel, m.joint, msg.velocity, i, m.rate, self.max_speed)
        self.mark_new(got)

    def mark_new(self, joints):
        """These joints have a new measurement."""
        wheels = set()
        for joint in joints:
            self.new_joints.add(joint)
            wheels.add(joint.rsplit("_", 1)[0])
        for wheel in wheels:
            self.mod_seq[wheel] += 1

    def module_health(self, wheel):
        """None, or (mag_ok, imu_ok, limit_switch) where the target reports them."""
        return None

    def is_live(self, joint, now):
        """Fed by ingest: it needs a recent sample. Computed by the adapter: always."""
        then = self.src_time.get(joint)
        if then is None or self.source_timeout <= 0.0:
            return True
        ok = fresh(now, then, self.source_timeout)
        if not ok and joint not in self._silent:
            self.get_logger().warn(
                f"{joint}: no source data for {self.source_timeout:.2f} s, not publishing it"
            )
            self._silent.add(joint)
        elif ok and joint in self._silent:
            self.get_logger().info(f"{joint}: source data back")
            self._silent.discard(joint)
        return ok

    def publish_feedback(self):
        if self.publish_on_new_data and self.src_time:
            if not self.new_data:
                return
            self.new_data = False
        now = self.get_clock().now()
        names = [j for j in JOINTS if (j in self.pos or j in self.vel) and self.is_live(j, now)]
        if names:
            self._publish(now.to_msg(), names)

    def _module(self, wheel, present, stamp):
        flag = WheelModuleState
        steer, drive = f"{wheel}_steer", f"{wheel}_drive"
        flags = 0
        if steer in present:
            flags |= flag.STEER_VALID | (flag.STEER_NEW if steer in self.new_joints else 0)
        if drive in present:
            flags |= flag.DRIVE_VALID | (flag.DRIVE_NEW if drive in self.new_joints else 0)
        health = self.module_health(wheel)
        if health is not None:
            mag_ok, imu_ok, limit = health
            flags |= flag.HEALTH_REPORTED | (flag.MAG_OK if mag_ok else 0)
            flags |= (flag.IMU_OK if imu_ok else 0) | (flag.LIMIT_SWITCH if limit else 0)
        times = [self.src_time[j] for j in (steer, drive) if j in self.src_time and j in present]

        def of(values, joint):
            return values.get(joint, math.nan) if joint in present else math.nan

        return {
            "wheel": wheel,
            "sample_time": max(times, key=lambda t: t.nanoseconds).to_msg() if times else stamp,
            "seq": self.mod_seq[wheel],
            "flags": flags,
            "steer_position": of(self.pos, steer),
            "steer_velocity": of(self.vel, steer),
            "drive_position": of(self.drive_pos, drive),
            "drive_velocity": of(self.vel, drive),
            "steer_position_variance": self.var.get(steer),
            "drive_velocity_variance": self.var.get(drive),
            "steer_effort": self.applied.get(steer),
            "drive_effort": self.applied.get(drive),
        }

    def _publish(self, stamp, names):
        present = set(names)
        modules = [
            self._module(w, present, stamp)
            for w in WHEELS
            if f"{w}_steer" in present or f"{w}_drive" in present
        ]
        self.new_joints = set()
        self.fb_seq += 1
        self.feedback_pub.publish(make_wheel_feedback(stamp, self.SOURCE, self.fb_seq, modules))
        self.joint_pub.publish(
            make_joint_state(
                stamp,
                names,
                position=[self.pos.get(j, math.nan) for j in names],
                velocity=[self.vel.get(j, math.nan) for j in names],
            )
        )
