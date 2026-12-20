"""The wheel joints of the real rover: raw board states to joint states, efforts to board duties.

Per wheel the node publishes an Stm32BoardCommand (motor duties, already scaled and signed, stamped
like the effort they come from) and reads the Stm32BoardState and the BoardHeartbeat of hw/<w>, the
real board node behind its command mux. Nothing else knows about counts, zeros or signs.

Command: EffortIntake clamps mobility/effort_cmd and applies the deadband, max_duty and hysteresis,
and cmd_sign of each joint flips it. A steering duty into a pressed end stop is cut to zero
(LimitGuard, limit_guard). All eight duties are checked before any is sent (DutyCheck). A
new effort is sent at once, two sends at least min_send_interval apart, and the last effort is
repeated at update_rate once none arrived for repeat_after. Zeros go out from the start, after
effort_timeout of silence and while the brake is engaged. A wheel whose board is not ready in a
fresh health report gets no command and gives no joint state.

Joint states: WheelTrack applies the calibration to the raw sensor values and turns them into the
wheel angle, the wheel speed and the steering angle; read_sign and read_scale make them the joint's
own. A set goes out as soon as every wheel sent a new sample; the timer publishes when no set
completes. mobility/joint_states goes out only when all four steering joints are usable. Every
cycle mobility/joint_health says, for every joint, its values, age and why it is not fine, with
the fixed reasons of joint_reasons.py.

Every value changes while the node runs (WheelParameterTable). A live one applies at once and keeps
the brake, the hysteresis and the pacing state. A restart one rebuilds the node's parts once,
restart_delay after the first change: every board gets its zero duty first, on the topics in use,
then the parts are made from the new values, and no motion goes out until an effort of zero
arrives. A rebuild that fails keeps the old parts, the zero duties and the wait. A brake stays
engaged through it.
"""

from dataclasses import replace

from rclpy.clock import ClockType
from rclpy.time import Time
from rover_drive_adapter_kit.adapter_node import AdapterNode
from rover_drive_joints.health.joint_health_report import JointRow
from rover_drive_joints.health.joint_reasons import JointFacts, JointReasons
from rover_drive_joints.joint_names import JOINTS
from rover_node_kit.node.live_changes import RestartRun, ZeroWait
from rover_node_kit.node.live_parameters import LiveParameters
from rover_node_kit.node.parameters import NodeParameters, RequiredSettings
from rover_node_kit.node.runner import NodeProcess
from rover_node_kit.safety.brake_follower import BrakeFollower
from rover_node_kit.safety.freshness import Freshness
from rover_node_kit.values.wheels import WHEELS

from rover_joints.common.board_gate import BoardGate
from rover_joints.common.data_age import DataAge
from rover_joints.common.send_pacer import SendPacer
from rover_joints.wheels.board_links import BoardLinks
from rover_joints.wheels.parameters.estimation_parameters import JOINT_COUNTS, EstimationParameters
from rover_joints.wheels.parameters.wheel_parameters import WheelParameterTable
from rover_joints.wheels.steering.limit_guard import LimitGuard
from rover_joints.wheels.wheel_board_settings import WheelBoardSettings
from rover_joints.wheels.wheel_facts import WheelFacts
from rover_joints.wheels.wheel_map import DutyCheck, WheelMap
from rover_joints.wheels.wheel_track import WheelTrack

NUMBERS = (
    "feedback_max_wait",
    "max_stamp_offset",
    "health_timeout",
    "ready_grace",
    "restart_delay",
)


class WheelJointsNode(AdapterNode):
    """The node wheel_joints.

    Example:
        node = WheelJointsNode()  # settings: configs/joints/mobility/
        rclpy.spin(node)
    """

    SETTINGS_FILE = "configs/joints/mobility/wheels.yaml and calibration/"
    JOINT_KEYS = (*AdapterNode.JOINT_KEYS, "read_sign", "read_scale", *JOINT_COUNTS)
    TAKES_CHANGES = True  # every parameter is live or restart, see WheelParameterTable

    def __init__(self, **node_kwargs):
        super().__init__("wheel_joints", **node_kwargs)
        p = RequiredSettings(self, self.SETTINGS_FILE).read
        values = {name: p(name) for name in NUMBERS}
        NodeParameters.guard(self, list(NUMBERS), positive=NUMBERS)
        self._check_joints()
        settings = WheelBoardSettings.read(p, self._joint_values())
        self._take_settings(settings)
        self.max_wait = float(values["feedback_max_wait"])
        self.max_stamp_offset = float(values["max_stamp_offset"])
        estimation = EstimationParameters.read(p, self.has_parameter)
        self.tracks = {w: WheelTrack(estimation[w]) for w in WHEELS}
        self.gate = BoardGate(
            settings.require_health, float(values["health_timeout"]), float(values["ready_grace"])
        )
        self.age = DataAge(self.max_stamp_offset, self.source_timeout)
        self.facts = WheelFacts(self.tracks, self.gate, self.age, self.max_speed)
        self.limit_guard = bool(p("limit_guard"))  # no steering duty into a pressed end stop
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
        self.links = BoardLinks(self, settings, self.on_state, self.on_health)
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

    def _joint_values(self):
        """{<joint>.<key>: value} of the parameters under joints."""
        return NodeParameters.group(self, "joints")

    def _take_settings(self, settings):
        """The restart values, into the places the node reads them from."""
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

    # -- command -----------------------------------------------------------------
    def send_step(self):
        """The timer: the repeat, or an effort that waited for the spacing."""
        now = self._seconds()
        if self.pacer.expired(now):
            self._send_paced(repeat=not self.pacer.pending)
        else:
            self._arm(now)  # it had become ready before a new effort moved it

    def on_effort(self, msg):
        super().on_effort(msg)
        self.effort_stamp = msg.header.stamp
        self.zero_wait.passes(all(abs(self.u[j]) <= self.stop_effort for j in JOINTS))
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
        if self.stopped or self.brake or self.zero_wait.waiting:
            u = dict.fromkeys(JOINTS, 0.0)
        duty = {j: self.cmd_sign[j] * self.duty(j, u[j]) for j in JOINTS}
        self._guard_limits(duty)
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
                self.links.commands[wheel].publish(command)

    def _guard_limits(self, duty):
        """Cut a steering duty that turns into a pressed end stop, as the board's own rule has
        it, and keep the words for the joint health. `duty` is changed in place."""
        for wheel in WHEELS:
            joint = f"{wheel}_steer"
            cut = ""
            if self.limit_guard:
                duty[joint], cut = LimitGuard.apply(duty[joint], *self.tracks[wheel].switches)
            self.facts.cuts[joint] = cut

    def _command_stamp(self):
        """The stamp of the effort the duties come from; the time of the send for an unstamped one.
        A simulator in lockstep pairs the command with the state it answers by this stamp."""
        stamp = self.effort_stamp
        if stamp is None or (stamp.sec == 0 and stamp.nanosec == 0):
            return self.sent_time.to_msg()
        return stamp

    def on_brake(self, engaged):
        changed, self.brake = engaged != self.brake, engaged
        if changed and engaged:
            self._send_paced()  # at once, whatever the spacing
        elif changed:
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
        self.limit_guard = bool(value("limit_guard"))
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
        self.age.max_offset, self.age.timeout = self.max_stamp_offset, self.source_timeout
        estimation = EstimationParameters.read(value, self.has_parameter)
        for wheel, track in self.tracks.items():
            track.configure(estimation[wheel])
        self.gate.timeout = float(value("health_timeout"))
        self.gate.grace = float(value("ready_grace"))
        self.live.set_delay(float(value("restart_delay")))
        period = 1.0 / float(value("update_rate"))
        self.pacer.configure(
            float(value("min_send_interval")), period, float(value("repeat_after"))
        )
        if "update_rate" in changed:
            self.rate = float(value("update_rate"))
            self._feedback_timer.timer_period_ns = int(period * 1e9)
            self._feedback_timer.reset()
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
            self.links.commands[wheel].publish(self.wheels.command(stamp, 0.0, 0.0))

    def _rebuild(self):
        """Make the parts from the parameters now and swap them in when all are made."""
        settings = WheelBoardSettings.read(self._value, self._joint_values())
        links = BoardLinks(self, settings, self.on_state, self.on_health)
        self.links.close()
        self.links = links
        self._take_settings(settings)
        self.gate = BoardGate(
            settings.require_health,
            float(self._value("health_timeout")),
            float(self._value("ready_grace")),
        )
        self.facts.gate = self.gate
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
        if self.gate.take(msg, self._seconds()):
            self.tracks[wheel].board_restarted()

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
        self.age.heard(wheel)
        now = self.get_clock().now().nanoseconds
        stamp = max(self._nanoseconds(steer.stamp), self._nanoseconds(drive.stamp))
        sample = stamp if stamp > 0 and self._fresh(stamp, now, track, wheel) else None
        ready = self.gate.open(wheel, self._seconds())
        before = track.disagreements
        if not track.take(None if sample is None else sample * 1e-9, steer, drive, ready):
            return
        if track.disagreements > before:
            self.get_logger().warn(
                f"{wheel}: the steering magnet and encoder moved apart, old angle held "
                f"({track.disagreements} times so far)",
                throttle_duration_sec=5.0,
            )
        stamp = min(stamp, now)  # a stamp just ahead of the clock would not count as fresh
        self.age.accepted(wheel, self._seconds())
        joints = (f"{wheel}_steer", f"{wheel}_drive")
        for joint in joints:
            self.src_time[joint] = Time(nanoseconds=stamp, clock_type=ClockType.ROS_TIME)
        self.mark_new(joints)
        self.new_wheels.add(wheel)
        if len(self.new_wheels) == len(WHEELS):
            self.new_wheels.clear()
            self.last_set = self.get_clock().now()
            self._publish_outputs()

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

    def feedback_step(self):
        """The timer: publish unless complete sets are arriving."""
        now = self.get_clock().now()
        if not Freshness.fresh(now, self.last_set, self.max_wait):
            self._publish_outputs()

    def _publish_outputs(self):
        """The usable values of every wheel as joint states, and the joint health."""
        self._output()
        self.publish_feedback()

    def joint_rows(self, now):
        """The row of each joint: the first reason that holds, with its latest values."""
        seconds = now.nanoseconds * 1e-9
        rows = {}
        for joint in JOINTS:
            facts = self.facts.of(joint, seconds)
            level, reason = JointReasons.joint(facts)
            row = self.row(joint, level, reason, joint.split("_")[0], now)
            rows[joint] = replace(
                row,
                reasons=tuple(why for _, why in JointReasons.holding(facts)),
                limit1=JointFacts.switch(facts.limit1),
                limit2=JointFacts.switch(facts.limit2),
                note=facts.cut,
            )
        return rows

    def extra_rows(self, now):
        """The row of the commands: sending, or why the boards get zeros."""
        seconds = now.nanoseconds * 1e-9
        effort = any(Freshness.fresh(now, self.u_time.get(j), self.effort_timeout) for j in JOINTS)
        ready = all(self.gate.open(wheel, seconds) for wheel in WHEELS)
        level, reason = JointReasons.commands(self.brake, effort, ready)
        return {"commands": JointRow(level, reason, "wheel_joints")}

    def _seconds(self):
        return self.get_clock().now().nanoseconds * 1e-9


def main():
    """ros2 run rover_joints wheel_joints."""
    NodeProcess.run(WheelJointsNode, WheelJointsNode.stop_motors, NodeProcess.events_executor)
