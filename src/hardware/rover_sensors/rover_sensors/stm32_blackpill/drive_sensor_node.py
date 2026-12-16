"""The real rover, reading side: wheel board states to feedback.

Each wheel's sensor node (fr_sensor ... bl_sensor) publishes one WheelBoardState per sensor frame on
a topic of its own, hw/drive/<wheel>/wheel_state: state_topic with {w} in place of the wheel.
The board measures the wheel speed and fuses the steering angle; this node integrates the speed into
the wheel angle and takes the steering rate from the angle. A wheel counts while its board is ready
and healthy in can/health. A set is complete when every wheel sent new data, and is then published
at once; the timer publishes when no set completes. The effort in the feedback is what
rover_actuators' drive_actuator last said it sent (mobility/applied_effort), NaN without it.

backend: dryrun subscribes nothing, so there is no feedback and the controller stays in
feedback_stale.
"""

from functools import partial

from rclpy.clock import ClockType
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from rover_drive_adapter_kit.feedback.feedback_node import FeedbackNode
from rover_msgs.msg import CanHealth, WheelBoardState, WheelFeedback, WheelModuleState
from rover_node_kit.node.parameters import NodeParameters, RequiredSettings
from rover_node_kit.node.runner import NodeProcess
from rover_node_kit.safety.freshness import Freshness
from rover_node_kit.values.wheels import WHEELS
from sensor_msgs.msg import JointState

from rover_sensors.stm32_blackpill.board_gate import BoardGate
from rover_sensors.stm32_blackpill.wheel_track import WheelTrack

NUMBERS = (
    "feedback_max_wait",
    "max_stamp_offset",
    "sensor_depth",
    "applied_effort_timeout",
    "steer_rate_window",
    "health_timeout",
)
SWITCHES = ("feedback_on_complete", "require_health")
TOPICS = ("state_topic", "health_topics", "applied_effort_topic")
TOPICS_FILE = "config/can_topics.yaml of rover_can"
# WheelBoardState flag -> WheelModuleState flag
MODULE_FLAGS = (
    (WheelBoardState.LIMIT_LEFT, WheelModuleState.LIMIT_LEFT),
    (WheelBoardState.LIMIT_RIGHT, WheelModuleState.LIMIT_RIGHT),
    (WheelBoardState.STEER_CUT, WheelModuleState.STEER_CUT),
)


class DriveSensorNode(FeedbackNode):
    """The reading half of the real drive adapter.

    Example:
        node = DriveSensorNode()
        rclpy.spin(node)
    """

    SOURCE = WheelFeedback.SOURCE_REAL
    SETTINGS_FILE = "configs/mobility/targets/real_drive.yaml, board_health.yaml"
    INGESTS_JOINT_STATES = False  # it reads state_topic

    def __init__(self, **node_kwargs):
        super().__init__("drive_sensor", **node_kwargs)
        p = RequiredSettings(self, self.SETTINGS_FILE).read
        self.backend = p("backend")
        if self.backend not in ("elec", "dryrun"):
            raise ValueError(f"parameter backend must be elec or dryrun, got {self.backend!r}")
        values = {name: p(name) for name in (*NUMBERS, *SWITCHES)}
        NodeParameters.guard(
            self,
            list(NUMBERS),
            positive=NUMBERS,
            fixed=(*NUMBERS, *SWITCHES, "backend"),
        )
        self.on_complete = bool(values["feedback_on_complete"])
        self.max_wait = float(values["feedback_max_wait"])
        self.max_stamp_offset = float(values["max_stamp_offset"])
        self.applied_timeout = float(values["applied_effort_timeout"])
        window = float(values["steer_rate_window"])
        self.tracks = {w: WheelTrack(self.source_timeout, window) for w in WHEELS}
        self.gate = BoardGate(bool(values["require_health"]), float(values["health_timeout"]))
        # real wheel speed per speed the board reports, for a wheel whose gearing differs
        self.speed_scale = {
            w: float(NodeParameters.read(self, f"speed_scale.{w}", 1.0)) for w in WHEELS
        }
        self.new_wheels = set()  # since the last complete set
        self.last_set = None  # when it was published
        self.late = 0  # samples dropped for their time stamp
        self.sent = {}  # joint -> effort, the newest mobility/applied_effort
        self.sent_time = None  # when it arrived
        name_of = RequiredSettings(self, TOPICS_FILE).read
        topics = {name: name_of(name) for name in TOPICS}
        # checked with either backend, so a file without {w} fails on the bench too
        topics["state_topic"] = {w: self.wheel_topic(topics["state_topic"], w) for w in WHEELS}
        if self.backend == "elec":
            self._connect(topics, int(values["sensor_depth"]))
        else:
            self.get_logger().warn("backend = dryrun: nothing is read, no feedback")
        self.create_timer(1.0 / self.rate, self.step)

    def _connect(self, topics, depth):
        # reliable and deep, so a burst that waits for this process is not thinned
        for wheel, topic in topics["state_topic"].items():
            self.create_subscription(
                WheelBoardState,
                topic,
                partial(self.on_state, wheel=wheel),
                QoSProfile(depth=depth),
            )
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for topic in topics["health_topics"]:
            self.create_subscription(
                CanHealth, topic, partial(self.on_health, source=topic), latched
            )
        self.create_subscription(JointState, topics["applied_effort_topic"], self.on_applied, 10)

    @staticmethod
    def wheel_topic(template, wheel):
        """The state topic of `wheel`: {w} in the template replaced by it.

        Example:
            >>> DriveSensorNode.wheel_topic("hw/drive/{w}/wheel_state", "fr")
            'hw/drive/fr/wheel_state'
        """
        if "{w}" not in template:
            raise ValueError(
                f"parameter state_topic must hold {{w}}, one topic per wheel, got {template!r}"
            )
        return template.replace("{w}", wheel)

    # -- inputs ------------------------------------------------------------------
    def on_state(self, msg, wheel=None):
        """One sensor frame of one wheel. wheel: whose topic it came on; a state naming another
        wheel is dropped."""
        if wheel is None:
            wheel = msg.wheel
        if wheel not in self.tracks or msg.wheel != wheel:
            self.get_logger().warn(
                f"a state of wheel {msg.wheel!r} on the topic of {wheel!r} dropped",
                throttle_duration_sec=5.0,
            )
            return
        now = self.get_clock().now().nanoseconds
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if abs(now - stamp) * 1e-9 > self.max_stamp_offset:
            # too old to act on, or from another clock: dropped, so a lasting fault stops the rover
            self.late += 1
            self.get_logger().warn(
                f"{wheel}: sample stamped {(now - stamp) * 1e-9:.2f} s from the node clock dropped "
                f"({self.late} so far)",
                throttle_duration_sec=5.0,
            )
            return
        stamp = min(stamp, now)  # a stamp just ahead of the clock would not count as fresh
        self.tracks[wheel].take(stamp * 1e-9, msg)
        joints = (f"{wheel}_steer", f"{wheel}_drive")
        for joint in joints:
            self.src_time[joint] = Time(nanoseconds=stamp, clock_type=ClockType.ROS_TIME)
        self.new_data = True
        self.mark_new(joints)
        self.new_wheels.add(wheel)
        if self.on_complete and len(self.new_wheels) == len(WHEELS):
            self.new_wheels.clear()
            self.last_set = self.get_clock().now()
            self.publish_feedback()

    def on_health(self, msg, source=""):
        """A can_manager's report."""
        self.gate.take(msg.boards, self._seconds(), source)

    def on_applied(self, msg):
        """What the command side says it sent."""
        self.sent = dict(zip(msg.name, msg.effort, strict=False))
        self.sent_time = self.get_clock().now()

    # -- feedback ----------------------------------------------------------------
    def module_health(self, wheel):
        if self.backend == "dryrun":
            return None  # no sensor topics
        flags = self.tracks[wheel].flags
        filter_ok = not flags & WheelBoardState.FILTER_FAULT
        limit = flags & (WheelBoardState.LIMIT_LEFT | WheelBoardState.LIMIT_RIGHT)
        return filter_ok, filter_ok, bool(limit)

    def module_extra(self, wheel):
        track = self.tracks[wheel]
        flags = sum(out for source, out in MODULE_FLAGS if track.flags & source)
        currents = {"drive_current": track.drive_current, "steer_current": track.steer_current}
        return flags, currents

    def _output(self):
        """The usable values of every wheel into the feedback state."""
        now = self._seconds()
        for wheel, track in self.tracks.items():
            steer, drive = self.maps[f"{wheel}_steer"], self.maps[f"{wheel}_drive"]
            usable = self.gate.open(wheel, now)
            if usable and track.angle is not None:
                self.pos[steer.joint] = steer.value(track.angle)
                self.vel[steer.joint] = steer.rate(track.angle_rate)
            else:
                self.pos.pop(steer.joint, None)
                self.vel.pop(steer.joint, None)
            speed = None if track.speed is None else drive.rate(track.speed)
            if usable and speed is not None and abs(speed) <= self.max_speed:
                self.vel[drive.joint] = speed * self.speed_scale[wheel]
            else:
                self.vel.pop(drive.joint, None)  # never an old or implausible speed as fresh
            self.drive_pos[drive.joint] = drive.rate(track.position) * self.speed_scale[wheel]

    def publish_feedback(self):
        """The usable wheels, with the effort last sent while the command side still says it."""
        self._output()
        now = self.get_clock().now()
        self.applied = (
            self.sent if Freshness.fresh(now, self.sent_time, self.applied_timeout) else {}
        )
        super().publish_feedback()

    def step(self):
        """The timer: publish unless complete sets are arriving."""
        now = self.get_clock().now()
        # while complete sets arrive they are the feedback, one each
        if not (self.on_complete and Freshness.fresh(now, self.last_set, self.max_wait)):
            self.publish_feedback()

    def _seconds(self):
        return self.get_clock().now().nanoseconds * 1e-9


def main():
    NodeProcess.run(DriveSensorNode, make_executor=NodeProcess.events_executor)
