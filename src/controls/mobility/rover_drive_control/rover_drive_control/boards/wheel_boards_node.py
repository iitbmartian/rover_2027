"""The wheel boards of the drive on every target: efforts to board commands, states to feedback.

Per wheel the node publishes an Stm32BoardCommand on hw/<w>/command (motor duties, already scaled
and signed, stamped like the effort they come from) and reads the Stm32BoardState on hw/<w>/state
and the BoardHeartbeat on hw/<w>/health. The board is the real board node or, on a simulated target,
the simulator's WheelBoardEmulator. mobility/effort_cmd becomes the duties: EffortIntake of the kit
clamps it, applies the deadband, max_duty and hysteresis, and cmd_sign of each joint flips it. All
eight duties are checked before any is sent (DutyCheck). With send_on_arrival a new effort is sent
at once, two sends at least min_send_interval apart, and the last effort is repeated at update_rate
once none arrived for repeat_after; zeros go out from the start and after effort_timeout of silence.
A brake that engages is sent at once, as zero duty or, with brake_hold, as the controller's braking
effort. A wheel whose board is not ready in a fresh health report gets no command and gives no
feedback.

The wheel angle is integrated from the speed, the steering rate comes from the angle over
steer_rate_window (WheelTrack). A set is complete when every wheel sent a new sample, and is then
published at once; the timer publishes when no set completes.
"""

from functools import partial

from rclpy.clock import ClockType
from rclpy.qos import QoSProfile
from rclpy.time import Time
from rover_drive_adapter_kit.adapter_node import AdapterNode
from rover_drive_joints.joint_names import JOINTS
from rover_msgs.msg import (
    BoardHeartbeat,
    Stm32BoardCommand,
    Stm32BoardState,
    WheelFeedback,
    WheelModuleState,
)
from rover_node_kit.node.parameters import NodeParameters, RequiredSettings
from rover_node_kit.node.qos import LATCHED
from rover_node_kit.node.runner import NodeProcess
from rover_node_kit.safety.brake_follower import BrakeFollower
from rover_node_kit.safety.freshness import Freshness
from rover_node_kit.values.wheels import WHEELS

from rover_drive_control.boards.board_gate import BoardGate
from rover_drive_control.boards.send_pacer import SendPacer
from rover_drive_control.boards.wheel_map import DutyCheck, WheelMap
from rover_drive_control.boards.wheel_track import WheelTrack

SOURCES = {
    "mock": WheelFeedback.SOURCE_MOCK,
    "gazebo": WheelFeedback.SOURCE_GAZEBO,
    "unity": WheelFeedback.SOURCE_UNITY,
    "real": WheelFeedback.SOURCE_REAL,
}
NUMBERS = ("feedback_max_wait", "max_stamp_offset", "steer_rate_window", "health_timeout")
DEPTHS = ("state_depth", "command_depth")
SWITCHES = ("feedback_on_complete", "require_health", "send_on_arrival", "brake_hold")
TOPIC_KEYS = ("command", "state", "health")


class WheelBoardsNode(AdapterNode):
    """The node wheel_boards.

    Example:
        node = WheelBoardsNode()  # settings: the wheel_boards block of the target's file
        rclpy.spin(node)
    """

    SETTINGS_FILE = "the wheel_boards block of the target's file"

    def __init__(self, **node_kwargs):
        super().__init__("wheel_boards", **node_kwargs)
        p = RequiredSettings(self, self.SETTINGS_FILE).read
        target = p("feedback_source")
        if target not in SOURCES:
            raise ValueError(f"parameter feedback_source must be one of {list(SOURCES)}")
        self.SOURCE = SOURCES[target]
        values = {name: p(name) for name in (*NUMBERS, *DEPTHS, *SWITCHES)}
        positive = (*NUMBERS, *DEPTHS)
        NodeParameters.guard(self, list(positive), positive=positive, fixed=(*positive, *SWITCHES))
        for name in SWITCHES:
            if not isinstance(values[name], bool):
                raise ValueError(f"parameter {name} must be true or false")
        self._check_joints()
        self.on_complete = values["feedback_on_complete"]
        self.max_wait = float(values["feedback_max_wait"])
        self.max_stamp_offset = float(values["max_stamp_offset"])
        self.on_arrival = values["send_on_arrival"]
        self.brake_hold = values["brake_hold"]
        self.wheels = WheelMap(p("wheel.steer_motor"), p("wheel.drive_motor"))
        NodeParameters.guard(
            self, [], fixed=("wheel.steer_motor", "wheel.drive_motor", *self._topic_names())
        )
        window = float(values["steer_rate_window"])
        self.tracks = {w: WheelTrack(self.source_timeout, window) for w in WHEELS}
        self.gate = BoardGate(values["require_health"], float(values["health_timeout"]))
        self.brake = False
        self.effort_stamp = None  # of the newest effort message, which the commands carry
        self.stopped = False  # exiting: nothing but zeros from now on
        self.sent = {}  # joint -> the effort last sent to the boards
        self.sent_time = None
        self.new_wheels = set()  # since the last complete set
        self.last_set = None  # when it was published
        self.late = 0  # samples dropped for their time stamp
        self._init_pacing(p)
        topics = {key: self._topic(p(f"topics.{key}")) for key in TOPIC_KEYS}
        self._connect(topics, int(values["state_depth"]), int(values["command_depth"]))
        BrakeFollower(self, self.on_brake)
        self.timer = self.create_timer(1.0 / self.rate, self.send_step)
        self.create_timer(1.0 / self.rate, self.feedback_step)

    def _check_joints(self):
        for name in sorted(NodeParameters.group(self, "joints")):
            if name.split(".")[0] not in JOINTS:
                raise ValueError(f"parameter joints.{name}: no such joint, one of {list(JOINTS)}")
        for joint, sign in self.cmd_sign.items():
            if abs(sign) != 1.0:
                raise ValueError(f"parameter joints.{joint}.cmd_sign must be 1 or -1")

    @staticmethod
    def _topic_names():
        return tuple(f"topics.{key}" for key in TOPIC_KEYS)

    @staticmethod
    def _topic(template):
        if "{w}" not in template:
            raise ValueError(f"a topic must hold {{w}}, the place of the wheel name: {template!r}")
        return template

    def _init_pacing(self, p):
        period = 1.0 / self.rate
        min_interval = float(p("min_send_interval"))
        repeat_after = float(p("repeat_after"))
        names = ["min_send_interval", "repeat_after"]
        NodeParameters.guard(self, names, positive=names, fixed=names)
        if not 0.0 < min_interval <= period:
            raise ValueError(f"parameter min_send_interval must be above 0, at most {period:g} s")
        if not period <= repeat_after <= self.effort_timeout:
            raise ValueError(
                f"parameter repeat_after must be {period:g} s to effort_timeout "
                f"{self.effort_timeout:g} s"
            )
        self.pacer = SendPacer(min_interval, period, repeat_after)

    def _connect(self, topics, state_depth, command_depth):
        self.command_pubs = {
            w: self.create_publisher(
                Stm32BoardCommand, topics["command"].replace("{w}", w), command_depth
            )
            for w in WHEELS
        }
        for wheel in WHEELS:
            # reliable and shallow: a busy computer reads the newest state, not a backlog
            self.create_subscription(
                Stm32BoardState,
                topics["state"].replace("{w}", wheel),
                partial(self.on_state, wheel=wheel),
                QoSProfile(depth=state_depth),
            )
            self.create_subscription(
                BoardHeartbeat,
                topics["health"].replace("{w}", wheel),
                partial(self.on_health, wheel=wheel),
                LATCHED,
            )

    # -- command -----------------------------------------------------------------
    def send_step(self):
        """The timer: the repeat, or with send_on_arrival an effort that waited for the spacing."""
        if not self.on_arrival:
            self.send(self.current_effort())
            return
        now = self._seconds()
        if self.pacer.expired(now):
            self._send_paced(repeat=not self.pacer.pending)
        else:
            self._arm(now)  # it had become ready before a new effort moved it

    def on_effort(self, msg):
        super().on_effort(msg)
        self.effort_stamp = msg.header.stamp
        if self.on_arrival:
            self._request()

    def _request(self):
        now = self._seconds()
        waiting = self.pacer.pending
        if self.pacer.offer(now):
            self._send_paced()
        elif not waiting:
            self._arm(now)

    def _send_paced(self, repeat=False):
        started = self._seconds()  # spacing and repeat count from start to start of the sends
        self.send(self.current_effort())
        self.pacer.sent(started, repeat)
        self._arm(self._seconds())

    def _arm(self, now):
        self.timer.timer_period_ns = int(self.pacer.wait(now) * 1e9)
        self.timer.reset()

    def send(self, u):
        """Publish the duty of every wheel whose board is ready."""
        if self.stopped or self._cut():
            u = dict.fromkeys(JOINTS, 0.0)
        duty = {j: self.cmd_sign[j] * self.duty(j, u[j]) for j in JOINTS}
        problem = DutyCheck.problem(duty)
        if problem:
            self.get_logger().error(f"no duty sent: {problem}", throttle_duration_sec=1.0)
            return
        self.sent, self.sent_time = dict(u), self.get_clock().now()
        stamp = self._command_stamp()
        now = self._seconds()
        for wheel in WHEELS:
            if self.gate.open(wheel, now):
                command = self.wheels.command(stamp, duty[f"{wheel}_steer"], duty[f"{wheel}_drive"])
                self.command_pubs[wheel].publish(command)

    def _command_stamp(self):
        """The stamp of the effort the duties come from; the time of the send for an unstamped one.
        A simulator in lockstep pairs the command with the state it answers by this stamp."""
        stamp = self.effort_stamp
        if stamp is None or (stamp.sec == 0 and stamp.nanosec == 0):
            return self.sent_time.to_msg()
        return stamp

    def _cut(self):
        """With brake_hold the controller's braking effort passes, else a brake gives zero."""
        return self.brake and not self.brake_hold

    def on_brake(self, engaged):
        changed, self.brake = engaged != self.brake, engaged
        if changed and self.on_arrival:
            if engaged:
                self._send_paced()  # at once, whatever the spacing
            else:
                self._request()

    def stop_motors(self):
        """Zeros, and only zeros afterwards: the node may be spun once more before it ends."""
        self.stopped = True
        for _ in range(3):
            self.send(dict.fromkeys(JOINTS, 0.0))

    # -- inputs ------------------------------------------------------------------
    def on_health(self, msg, wheel):
        """A board's heartbeat report."""
        if msg.board != wheel:
            self.get_logger().warn(
                f"a report of board {msg.board!r} on the topic of {wheel!r} dropped",
                throttle_duration_sec=5.0,
            )
            return
        self.gate.take(msg, self._seconds())

    def on_state(self, msg, wheel):
        """One state of one wheel board. A state naming another board is dropped."""
        if msg.board != wheel:
            self.get_logger().warn(
                f"a state of board {msg.board!r} on the topic of {wheel!r} dropped",
                throttle_duration_sec=5.0,
            )
            return
        steer, drive = self.wheels.steer(msg), self.wheels.drive(msg)
        track = self.tracks[wheel]
        now = self.get_clock().now().nanoseconds
        stamp = max(self._nanoseconds(steer.stamp), self._nanoseconds(drive.stamp))
        sample = stamp if stamp > 0 and self._fresh(stamp, now, track, wheel) else None
        ready = self.gate.open(wheel, self._seconds())
        if not track.take(None if sample is None else sample * 1e-9, steer, drive, ready):
            return
        stamp = min(stamp, now)  # a stamp just ahead of the clock would not count as fresh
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

    @staticmethod
    def _nanoseconds(stamp):
        return stamp.sec * 1_000_000_000 + stamp.nanosec

    def _fresh(self, stamp, now, track, wheel):
        """False for a sample too old to act on or from another clock, which is dropped."""
        if abs(now - stamp) * 1e-9 <= self.max_stamp_offset:
            return True
        if stamp * 1e-9 != track.sample_time:
            self.late += 1
            self.get_logger().warn(
                f"{wheel}: sample stamped {(now - stamp) * 1e-9:.2f} s from the node clock dropped "
                f"({self.late} so far)",
                throttle_duration_sec=5.0,
            )
        return False

    # -- feedback ----------------------------------------------------------------
    def module_health(self, wheel):
        track = self.tracks[wheel]
        filter_ok = "filter_fault" not in self.gate.flags(wheel)
        return filter_ok, filter_ok, track.limit1 or track.limit2

    def module_extra(self, wheel):
        track = self.tracks[wheel]
        flags = WheelModuleState.LIMIT_LEFT if track.limit1 else 0
        flags |= WheelModuleState.LIMIT_RIGHT if track.limit2 else 0
        flags |= WheelModuleState.STEER_CUT if "steer_cut" in self.gate.flags(wheel) else 0
        currents = {"drive_current": track.drive_current, "steer_current": track.steer_current}
        return flags, currents

    def _output(self):
        """The usable values of every wheel into the feedback state."""
        now = self._seconds()
        for wheel, track in self.tracks.items():
            steer, drive = f"{wheel}_steer", f"{wheel}_drive"
            usable = self.gate.open(wheel, now)
            if usable and track.angle is not None:
                self.pos[steer] = track.angle
                self.vel[steer] = track.angle_rate
            else:
                self.pos.pop(steer, None)
                self.vel.pop(steer, None)
            speed = track.speed
            if usable and speed is not None and abs(speed) <= self.max_speed:
                self.vel[drive] = speed
            else:
                self.vel.pop(drive, None)  # never an old or implausible speed as fresh
            self.drive_pos[drive] = track.position

    def publish_feedback(self):
        """The usable wheels, with the effort last sent while it is still fresh."""
        self._output()
        now = self.get_clock().now()
        fresh = Freshness.fresh(now, self.sent_time, self.effort_timeout)
        self.applied = self.sent if fresh else {}
        super().publish_feedback()

    def feedback_step(self):
        """The timer: publish unless complete sets are arriving."""
        now = self.get_clock().now()
        if not (self.on_complete and Freshness.fresh(now, self.last_set, self.max_wait)):
            self.publish_feedback()

    def _seconds(self):
        return self.get_clock().now().nanoseconds * 1e-9


def main():
    """ros2 run rover_drive_control wheel_boards."""
    NodeProcess.run(WheelBoardsNode, WheelBoardsNode.stop_motors, NodeProcess.events_executor)
