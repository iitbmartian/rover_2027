"""The wheel boards of the drive on every target: efforts to board commands, states to feedback.

Per wheel the node publishes an Stm32BoardCommand on hw/<w>/command (motor duties, already scaled
and signed, stamped like the effort they come from) and reads the Stm32BoardState on hw/<w>/state
and the BoardHeartbeat on hw/<w>/health. The board is the real board node or, on a simulated target,
the simulator's WheelBoardEmulator. mobility/effort_cmd becomes the duties: EffortIntake of the kit
clamps it, applies the deadband, max_duty and hysteresis, and cmd_sign of each joint flips it
(read_sign flips what is read, and read_scale corrects a joint that turns faster or slower than its
board reports). All eight duties are checked before any is sent (DutyCheck). With
send_on_arrival a new effort is sent at once, two sends at least min_send_interval apart, and the
last effort is repeated at update_rate once none arrived for repeat_after; zeros go out from the
start and after effort_timeout of silence. A brake that engages is sent at once, as zero duty or,
with brake_hold, as the controller's braking effort. A wheel whose board is not ready in a fresh
health report gets no command and gives no feedback.

Every value changes while the node runs. A live one (the duty values, pacing, timeouts, windows,
restart_delay) applies at once and keeps the brake, the hysteresis and the pacing state. A restart
one (switches, depths, topics, wheel map, signs) rebuilds the node's parts once, restart_delay after
the first change: every board gets its zero duty first, on the topics in use, then the parts are
made from the new values, and no motion goes out until an effort of zero arrives. A rebuild
that fails keeps the old parts, the zero duties and the wait. A brake stays engaged through it.

The boards send raw sensor frames: the drive's quadrature count becomes the wheel position and
speed over drive_rate_window, averaged with drive_speed_new_weight. The steering's magnet angle,
quadrature count and rate sensor go through the steering filter, whose noise values are the live
steer_filter parameters (WheelTrack).
mobility/run_motor runs one motor alone and mobility/calibrate fits calibration values from the
samples (WheelBench); the calibration.<wheel> parameters are applied to the raw values.
A set is complete when every wheel sent a new sample, and is then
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
from rover_node_kit.node.live_changes import RestartRun, ZeroWait
from rover_node_kit.node.live_parameters import LiveParameters
from rover_node_kit.node.parameters import NodeParameters, RequiredSettings
from rover_node_kit.node.qos import LATCHED
from rover_node_kit.node.runner import NodeProcess
from rover_node_kit.safety.brake_follower import BrakeFollower
from rover_node_kit.safety.freshness import Freshness
from rover_node_kit.values.rover_values import RoverValues
from rover_node_kit.values.wheels import WHEELS

from rover_drive_control.bench.independent_run import RunLimits
from rover_drive_control.boards.board_gate import BoardGate
from rover_drive_control.boards.send_pacer import SendPacer
from rover_drive_control.boards.wheel_bench import WheelBench
from rover_drive_control.boards.wheel_map import DutyCheck, WheelMap
from rover_drive_control.boards.wheel_parameters import (
    WheelBoardSettings,
    WheelEstimation,
    WheelParameterTable,
)
from rover_drive_control.boards.wheel_track import WheelTrack
from rover_drive_control.calibration.board_end_stop import BoardEndStop

SOURCES = {
    "mock": WheelFeedback.SOURCE_MOCK,
    "gazebo": WheelFeedback.SOURCE_GAZEBO,
    "unity": WheelFeedback.SOURCE_UNITY,
    "real": WheelFeedback.SOURCE_REAL,
}
NUMBERS = ("feedback_max_wait", "max_stamp_offset", "drive_rate_window", "health_timeout")
END_STOP_PERIOD = 1.0  # s, how often a board is told where its steering end stop is
RUN_NUMBERS = ("default_duty", "max_duty", "default_duration", "max_duration")


class WheelBoardsNode(AdapterNode):
    """The node wheel_boards.

    Example:
        node = WheelBoardsNode()  # settings: the wheel_boards block of the target's file
        rclpy.spin(node)
    """

    SETTINGS_FILE = "the wheel_boards block of the target's file"
    JOINT_KEYS = (*AdapterNode.JOINT_KEYS, "read_sign", "read_scale")
    TAKES_CHANGES = True  # every parameter is live or restart, see WheelParameterTable

    def __init__(self, **node_kwargs):
        super().__init__("wheel_boards", **node_kwargs)
        p = RequiredSettings(self, self.SETTINGS_FILE).read
        numbers = (*NUMBERS, "restart_delay")
        values = {name: p(name) for name in numbers}
        NodeParameters.guard(self, list(numbers), positive=numbers)
        self._check_joints()
        settings = WheelBoardSettings.read(p, self._joint_values())
        self._take_settings(settings)
        self.max_wait = float(values["feedback_max_wait"])
        self.max_stamp_offset = float(values["max_stamp_offset"])
        self.encoders = RoverValues.motors()["encoders"]
        estimation = WheelEstimation.read(p, self.has_parameter, self.encoders)
        self.tracks = {w: WheelTrack(estimation[w]) for w in WHEELS}
        self.gate = BoardGate(settings.require_health, float(values["health_timeout"]))
        self.end_stop = bool(p("steer_end_stop"))  # the boards' 130 degree steering stop
        self.end_told = {}  # wheel -> when its board was last told where the stop is
        self.brake = False
        self.effort_stamp = None  # of the newest effort message, which the commands carry
        self.stopped = False  # exiting: nothing but zeros from now on
        self.zero_wait = ZeroWait()  # after a restart: zeros until an effort of zero
        self.sent = {}  # joint -> the effort last sent to the boards
        self.sent_time = None
        self.new_wheels = set()  # since the last complete set
        self.last_set = None  # when it was published
        self.late = 0  # samples dropped for their time stamp
        self._init_pacing(p)
        self.bench = WheelBench(self, self._run_limits(p), p("run.record_folder"))
        self.command_pubs, self._board_subs = self._connect(settings)
        BrakeFollower(self, self.on_brake)
        self._make_timers()
        self._restart = RestartRun(self._stop_boards, self._rebuild, self.zero_wait)
        self.live = LiveParameters(
            self,
            WheelParameterTable.build(),
            self._apply_live,
            self._run_restart,
            float(values["restart_delay"]),
        )

    @staticmethod
    def _run_limits(get):
        return RunLimits(**{name: float(get(f"run.{name}")) for name in RUN_NUMBERS})

    def _joint_values(self):
        """{<joint>.<key>: value} of the parameters under joints."""
        return NodeParameters.group(self, "joints")

    def _take_settings(self, settings):
        """The restart values, into the places the node reads them from."""
        self.SOURCE = SOURCES[settings.source]
        self.on_complete = settings.on_complete
        self.on_arrival = settings.on_arrival
        self.brake_hold = settings.brake_hold
        self.publish_on_new_data = settings.publish_on_new_data
        self.cmd_sign = settings.cmd_sign
        self.read_sign = settings.read_sign
        self.read_scale = settings.read_scale
        self.wheels = WheelMap(settings.steer_motor, settings.drive_motor)

    def _make_timers(self):
        for name in ("timer", "_feedback_timer"):
            if hasattr(self, name):
                self.destroy_timer(getattr(self, name))
        self.timer = self.create_timer(1.0 / self.rate, self.send_step)
        self._feedback_timer = self.create_timer(1.0 / self.rate, self.feedback_step)

    def _check_joints(self):
        for name in sorted(NodeParameters.group(self, "joints")):
            if name.split(".")[0] not in JOINTS:
                raise ValueError(f"parameter joints.{name}: no such joint, one of {list(JOINTS)}")

    def _init_pacing(self, p):
        names = ["min_send_interval", "repeat_after"]
        NodeParameters.guard(self, names, positive=names)
        self.pacer = self._make_pacer(p)

    def _make_pacer(self, p):
        period = 1.0 / self.rate
        min_interval = float(p("min_send_interval"))
        repeat_after = float(p("repeat_after"))
        if not 0.0 < min_interval <= period:
            raise ValueError(f"parameter min_send_interval must be above 0, at most {period:g} s")
        if not period <= repeat_after <= self.effort_timeout:
            raise ValueError(
                f"parameter repeat_after must be {period:g} s to effort_timeout "
                f"{self.effort_timeout:g} s"
            )
        return SendPacer(min_interval, period, repeat_after)

    def _connect(self, settings):
        """(command publishers by wheel, every subscription), made from the settings. A failure
        destroys what was made and raises."""
        made = []
        try:
            pubs = {}
            for wheel in WHEELS:
                topic = settings.topics["command"].replace("{w}", wheel)
                pub = self.create_publisher(Stm32BoardCommand, topic, settings.command_depth)
                made.append(pub)
                pubs[wheel] = pub
            for wheel in WHEELS:
                # reliable and shallow: a busy computer reads the newest state, not a backlog
                made.append(
                    self.create_subscription(
                        Stm32BoardState,
                        settings.topics["state"].replace("{w}", wheel),
                        partial(self.on_state, wheel=wheel),
                        QoSProfile(depth=settings.state_depth),
                    )
                )
                made.append(
                    self.create_subscription(
                        BoardHeartbeat,
                        settings.topics["health"].replace("{w}", wheel),
                        partial(self.on_health, wheel=wheel),
                        LATCHED,
                    )
                )
        except Exception:
            self._destroy(made)
            raise
        return pubs, [m for m in made if m not in pubs.values()]

    def _destroy(self, parts):
        for part in parts:
            if hasattr(part, "publish"):
                self.destroy_publisher(part)
            else:
                self.destroy_subscription(part)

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
        self.bench.effort_seen(any(abs(self.u[j]) > self.stop_effort for j in JOINTS))
        self.effort_stamp = msg.header.stamp
        self.zero_wait.passes(all(abs(self.u[j]) <= self.stop_effort for j in JOINTS))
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
        if self.bench.active and not self.stopped:
            self._send_bench(u)
            return
        if self.stopped or self._cut() or self.zero_wait.waiting:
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
                self.command_pubs[wheel].publish(self._with_end_stop(command, wheel, now))

    def _send_bench(self, u):
        """The duties of a bench run in place of the efforts."""
        self.sent, self.sent_time = dict.fromkeys(JOINTS, 0.0), self.get_clock().now()
        now = self._seconds()
        for wheel, (steer, drive) in self.bench.duties().items():
            if self.gate.open(wheel, now):
                stamp = self.sent_time.to_msg()
                command = self.wheels.command(stamp, steer, drive)
                self.command_pubs[wheel].publish(self._with_end_stop(command, wheel, now))

    def _with_end_stop(self, command, wheel, now):
        """Once every END_STOP_PERIOD a command also says where the board's end stop is, so a
        board that restarted or missed it gets it again."""
        if now - self.end_told.get(wheel, -END_STOP_PERIOD) < END_STOP_PERIOD:
            return command
        self.end_told[wheel] = now
        steer = f"{wheel}_steer"
        signs = self.cmd_sign[steer], self.read_sign[steer]
        calibration = self.tracks[wheel].calibration.steer
        return BoardEndStop.of(calibration, *signs, self.end_stop).put(command)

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
        self.bench.step()  # a brake ends a bench run at once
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

    # -- parameters --------------------------------------------------------------
    def _value(self, name):
        return self.get_parameter(name).value

    def _apply_live(self, changed):
        """Take the live values into the places the node reads them from. The brake, the
        hysteresis state, the pacing state and the wait for a zero stay as they are."""
        value = self._value
        self.max_duty = float(value("max_duty"))
        self.start_effort = float(value("start_effort"))
        self.stop_effort = float(value("stop_effort"))
        for joint in JOINTS:
            own = f"joints.{joint}.deadband"
            self.deadband[joint] = float(
                value(own) if self.has_parameter(own) else value("deadband")
            )
        self.effort_timeout = float(value("effort_timeout"))
        self.max_wait = float(value("feedback_max_wait"))
        self.max_stamp_offset = float(value("max_stamp_offset"))
        self.source_timeout = float(value("source_timeout"))
        self.end_stop = bool(value("steer_end_stop"))
        self.end_told.clear()  # a new calibration or switch goes out with the next command
        estimation = WheelEstimation.read(value, self.has_parameter, self.encoders)
        for wheel, track in self.tracks.items():
            track.configure(estimation[wheel])
        self.gate.timeout = float(value("health_timeout"))
        self.bench.configure(self._run_limits(value), value("run.record_folder"))
        self.live.set_delay(float(value("restart_delay")))
        period = 1.0 / float(value("update_rate"))
        self.pacer.configure(
            float(value("min_send_interval")), period, float(value("repeat_after"))
        )
        if "update_rate" in changed:
            self.rate = float(value("update_rate"))
            self._feedback_timer.timer_period_ns = int(period * 1e9)
            self._feedback_timer.reset()
            if not self.on_arrival:
                self.timer.timer_period_ns = int(period * 1e9)
                self.timer.reset()
        for name in sorted(changed):
            self.get_logger().info(f"parameter {name} is now {changed[name]}")

    def _run_restart(self):
        self.get_logger().info("restart: parameters changed, sending the stop and rebuilding")
        error = self._restart.run()
        if error:
            self.get_logger().error(
                f"restart failed, the old parts keep running, zeros go out until a zero effort: "
                f"{error}"
            )
        else:
            self.get_logger().info("restart: rebuilt, zeros go out until a zero effort")

    def _stop_boards(self):
        """A zero duty to every wheel board, on the topics in use, whatever the health says."""
        stamp = self.get_clock().now().to_msg()
        for wheel in WHEELS:
            self.command_pubs[wheel].publish(self.wheels.command(stamp, 0.0, 0.0))

    def _rebuild(self):
        """Make the parts from the parameters now and swap them in when all are made."""
        settings = WheelBoardSettings.read(self._value, self._joint_values())
        pubs, subs = self._connect(settings)
        self._destroy([*self.command_pubs.values(), *self._board_subs])
        self.command_pubs, self._board_subs = pubs, subs
        self._take_settings(settings)
        self.gate = BoardGate(settings.require_health, float(self._value("health_timeout")))
        self.duty_on = dict.fromkeys(JOINTS, False)
        self.pacer = self._make_pacer(self._value)
        self._make_timers()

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
        self.bench.take(wheel, msg)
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
        magnet_ok = track.magnet_ok and "magnet_lost" not in self.gate.flags(wheel)
        return magnet_ok, track.rate_ok, track.limit1 or track.limit2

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
                self.pos[steer] = self.reading(steer, track.angle)
                self.vel[steer] = self.reading(steer, track.angle_rate)
            else:
                self.pos.pop(steer, None)
                self.vel.pop(steer, None)
            speed = track.speed
            if usable and speed is not None and abs(speed) <= self.max_speed:
                self.vel[drive] = self.reading(drive, speed)
            else:
                self.vel.pop(drive, None)  # never an old or implausible speed as fresh
            self.drive_pos[drive] = self.reading(drive, track.position)

    def reading(self, joint, value):
        """A board's value as the joint's own: turned by read_sign, made true by read_scale."""
        return self.read_sign[joint] * self.read_scale[joint] * value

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
