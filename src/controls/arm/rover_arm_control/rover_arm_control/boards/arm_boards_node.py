"""The arm motors to the arm boards: arm/motor_command to each board's command, and the boards to
arm/state.

Run with `ros2 launch rover_arm_control arm_nodes.launch.py`; every value is in
configs/arm/boards.yaml.
This node owns the arm-motor to board-motor map and its signs, the wait for a zero after a start,
a brake or a lost board, the command age, the ODrive start sequence, turns from gear ratio and zero
offset, and the axis speed limit. The board nodes of rover_can_boards only encode and decode.
Safe state: every duty and every axis velocity zero; a servo holds.

Every value changes while the node runs. A live one (lock.*, the axis speed limit, timing.*,
restart_delay) applies at once; the locks keep holding. A restart one (the motor map, the servos,
the axis boards, gear ratios, offsets and inverts, odrive.*) rebuilds the parts once, restart_delay
after the first change: every commanded board gets its stop first, on the topics in use, then the
parts are made from the new values, and no motion goes out until an arm/motor_command of zero
arrives. A rebuild that fails keeps the old parts, the stops and the wait. A brake stays engaged
through it.
"""

from rclpy.node import Node
from rclpy.time import Time
from rover_configs import ConfigLoader
from rover_msgs.msg import (
    ArmStatus,
    BoardHeartbeat,
    OdriveBoardCommand,
    OdriveBoardState,
    Stm32BoardCommand,
    Stm32MotorCommand,
    Stm32ServoBoardCommand,
)
from rover_node_kit.node.live_changes import RestartRun, ZeroWait
from rover_node_kit.node.live_parameters import LiveParameters
from rover_node_kit.node.parameters import NodeParameters, RequiredSettings
from rover_node_kit.node.qos import LATCHED
from rover_node_kit.node.runner import NodeProcess
from rover_node_kit.safety.brake_follower import BrakeFollower
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from rover_arm_control.boards.arm_parameters import AXES, PAIR_MOTORS, SERVOS, ArmParameterTable
from rover_arm_control.boards.board_outputs import BoardOutputs, MotorSlot, ServoSlot
from rover_arm_control.boards.command_lock import CommandLock, Verdict
from rover_arm_control.boards.odrive_axis import (
    AxisConfig,
    AxisStatus,
    AxisTarget,
    Change,
    OdriveAxis,
    Refusal,
)
from rover_arm_control.settings import BOARDS_FILE

# the command message of each class of boards.yaml, by its `messages`
COMMANDS = {"stm32": Stm32BoardCommand, "stm32_servo": Stm32ServoBoardCommand}

# read by the node, as the table lists
FIXED = (
    *(f"motors.{m}.{k}" for m in PAIR_MOTORS for k in ("board", "motor", "sign")),
    *(f"servos.{s}.{k}" for s in SERVOS for k in ("board", "invert")),
    *(
        f"axes.{a}.{k}"
        for a in AXES
        for k in ("board", "gear_ratio", "zero_offset_turns", "invert")
    ),
    *(f"odrive.{k}" for k in ("closed_loop_state", "velocity_mode")),
    "odrive.passthrough_input",
    "odrive.success_result",
)
LIVE = (
    "restart_delay",
    "lock.require_zero_after_stop",
    "lock.max_command_age",
    *(f"axes.{a}.max_velocity" for a in AXES),
    *(
        f"timing.{k}"
        for k in (
            "status_timeout",
            "mode_resend_period",
            "start_retry_period",
            "unheard_warning",
            "health_timeout",
        )
    ),
)
SIGNED = ("sign", "zero_offset_turns")
POSITIVE = (
    "gear_ratio",
    "status_timeout",
    "start_retry_period",
    "health_timeout",
    "restart_delay",
)


class ArmBoardsNode(Node):
    """Sends each arm board its command and reports which boards take commands.

    A board gets a command only when its lock lets it through, and an ODrive axis only while it is
    ready. An engaged brake sends every board a stop and every later command a stop, until a zero
    follows the release. A missing parameter stops the start, naming it and its file.

    Example:
        node = ArmBoardsNode(cli_args=PackageFiles().cli_args("arm_boards"))
    """

    def __init__(self, **node_kwargs):
        super().__init__("arm_boards", **node_kwargs)
        read = RequiredSettings(self, f"configs/{BOARDS_FILE}").read
        for name in (*FIXED, *LIVE):
            read(name)
        names = [n for n in (*FIXED, *LIVE) if isinstance(self._value(n), int | float)]
        NodeParameters.guard(
            self,
            names,
            signed=[n for n in names if n.rsplit(".", 1)[-1] in SIGNED],
            positive=[n for n in names if n.rsplit(".", 1)[-1] in POSITIVE],
        )
        self._messages = {s.name: s.messages for s in ConfigLoader().load().specs}
        self._health = {}  # board -> (BoardHeartbeat, time it came)
        self._was_ready = {}  # board -> readiness at the last look
        self._states = {}  # ODrive board -> newest OdriveBoardState
        self._warned = set()  # ODrive boards named in the unheard warning
        self._refused = {}  # board with a servo -> why its motor is refused now
        self._said = {}  # warning text -> time it was last logged
        self.mode = ""
        self.brake = False
        self._status_pub = self.create_publisher(ArmStatus, "arm_state", LATCHED)
        self._started = self._now()
        self._install(self._make_parts())
        self._follow()
        self._timer = self.create_timer(self._period(), self.tick)
        self._zero_wait = ZeroWait()  # after a restart: stops until a command of zero
        self._restart = RestartRun(self._stop_boards, self._rebuild, self._zero_wait)
        self.live = LiveParameters(
            self,
            ArmParameterTable.build(),
            self._apply,
            self._run_restart,
            float(self._value("restart_delay")),
        )
        self.get_logger().info("arm boards up, waiting for arm/motor_command")

    def _make_parts(self):
        """The parts made from the parameters now: (outputs, axes, axis boards, locks, publishers,
        subscriptions). A failure leaves nothing behind."""
        outputs = BoardOutputs(
            {
                m: MotorSlot(
                    self._value(f"motors.{m}.board"),
                    self._value(f"motors.{m}.motor"),
                    float(self._value(f"motors.{m}.sign")),
                )
                for m in PAIR_MOTORS
            },
            {
                s: ServoSlot(
                    self._value(f"servos.{s}.board"), bool(self._value(f"servos.{s}.invert"))
                )
                for s in SERVOS
            },
        )
        axes = {a: OdriveAxis(self._axis_config(a)) for a in AXES}
        axis_boards = {a: self._value(f"axes.{a}.board") for a in AXES}
        locks = {
            board: CommandLock(*self._lock_values())
            for board in (*outputs.boards, *axis_boards.values())
        }
        for lock in locks.values():
            lock.brake(self.brake)
        made = []
        try:
            commands = {}
            for board in outputs.boards:
                commands[board] = self.create_publisher(
                    COMMANDS[self._messages[board]], f"{board}_command", 10
                )
                made.append(commands[board])
            for board in axis_boards.values():
                commands[board] = self.create_publisher(OdriveBoardCommand, f"{board}_command", 10)
                made.append(commands[board])
            for board in locks:
                made.append(
                    self.create_subscription(
                        BoardHeartbeat,
                        f"{board}_health",
                        lambda msg, b=board: self.on_health(b, msg),
                        LATCHED,  # the board node's newest verdict, also from before this start
                    )
                )
            for board in axis_boards.values():
                made.append(
                    self.create_subscription(
                        OdriveBoardState,
                        f"{board}_state",
                        lambda msg, b=board: self.on_axis_state(b, msg),
                        10,
                    )
                )
        except Exception:
            self._destroy(made)
            raise
        return outputs, axes, axis_boards, locks, commands, made

    def _install(self, parts):
        self._outputs, self._axes, self._axis_boards, self._locks, self._commands, self._made = (
            parts
        )
        self._closed_loop = int(self._value("odrive.closed_loop_state"))
        self._success = int(self._value("odrive.success_result"))

    def _destroy(self, parts):
        for part in parts:
            if hasattr(part, "publish"):
                self.destroy_publisher(part)
            else:
                self.destroy_subscription(part)

    def _value(self, name):
        return self.get_parameter(name).value

    def _period(self):
        return float(self._value("timing.start_retry_period"))

    def _axis_config(self, axis):
        def number(name):
            return float(self._value(name))

        return AxisConfig(
            gear_ratio=number(f"axes.{axis}.gear_ratio"),
            zero_offset_turns=number(f"axes.{axis}.zero_offset_turns"),
            direction=-1.0 if self._value(f"axes.{axis}.invert") else 1.0,
            max_velocity=number(f"axes.{axis}.max_velocity"),
            closed_loop_state=int(self._value("odrive.closed_loop_state")),
            velocity_mode=int(self._value("odrive.velocity_mode")),
            passthrough_input=int(self._value("odrive.passthrough_input")),
            status_timeout=number("timing.status_timeout"),
            mode_resend_period=number("timing.mode_resend_period"),
        )

    def _lock_values(self):
        return (
            bool(self._value("lock.require_zero_after_stop")),
            float(self._value("lock.max_command_age")),
        )

    def _follow(self):
        self.create_subscription(JointState, "motor_command", self.on_motor_command, 10)
        self.create_subscription(String, "mode_in_use", self.on_mode, LATCHED)
        BrakeFollower(self, self.on_brake)

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _age(self, stamp):
        """Seconds since a message stamp, None for a message with no stamp."""
        if not (stamp.sec or stamp.nanosec):
            return None
        clock = self.get_clock()
        return (clock.now() - Time.from_msg(stamp, clock_type=clock.clock_type)).nanoseconds * 1e-9

    def _apply(self, changed):
        """Take the changed live values into the locks, the axes and the timer. The locks keep
        their brake and their wait for a zero."""
        names = set(changed)
        self.live.set_delay(float(self._value("restart_delay")))
        if any(n.startswith("lock.") for n in names):
            for lock in self._locks.values():
                lock.configure(*self._lock_values())
        for axis, odrive in self._axes.items():
            odrive.configure(
                max_velocity=float(self._value(f"axes.{axis}.max_velocity")),
                status_timeout=float(self._value("timing.status_timeout")),
                mode_resend_period=float(self._value("timing.mode_resend_period")),
            )
        if "timing.start_retry_period" in names:
            self.destroy_timer(self._timer)
            self._timer = self.create_timer(self._period(), self.tick)
        for name in sorted(names):
            self.get_logger().info(f"parameter {name} is now {changed[name]}")

    def _run_restart(self):
        self.get_logger().info("restart: parameters changed, sending the stops and rebuilding")
        error = self._restart.run()
        if error:
            self.get_logger().error(
                "restart failed, the old parts keep running, stops go out until a zero command: "
                f"{error}"
            )
        else:
            self.get_logger().info("restart: rebuilt, stops go out until a zero command")

    def _stop_boards(self):
        """Every commanded board a stop on the topics in use: zero duties, zero axis velocity."""
        for board in self._outputs.boards:
            self._publish_duties(board, (0.0, 0.0))
        for axis, board in self._axis_boards.items():
            refusal, command = self._axes[axis].command(AxisTarget(velocity=0.0), self._now())
            if refusal is Refusal.NONE:
                self._commands[board].publish(self._axis_message(command))

    def _rebuild(self):
        """Make the parts from the parameters now and swap them in when all are made."""
        parts = self._make_parts()
        self._destroy(self._made)
        self._install(parts)
        self._health, self._was_ready, self._states, self._refused = {}, {}, {}, {}
        self._warned = set()
        self._started = self._now()

    def _is_zero(self, values):
        """True when every motor of every board and every axis is commanded exactly 0."""
        return all(self._outputs.zero(b, values) for b in self._outputs.boards) and all(
            values.get(axis, 0.0) == 0.0 for axis in self._axis_boards
        )

    def on_mode(self, msg):
        """Follow the arm mode, for arm/state."""
        self.mode = msg.data
        self._publish_status()

    def on_brake(self, engaged):
        """Follow the brake: engaging it sends every board a stop."""
        changed = engaged != self.brake
        self.brake = engaged
        for lock in self._locks.values():
            lock.brake(engaged)
        if engaged:
            self._send_all({}, None)
        if changed:
            self._publish_status()

    def on_health(self, board, msg):
        """Keep the newest health report of a board; a board that stops being ready needs a zero."""
        self._health[board] = (msg, self._now())
        self._note_ready(board, msg.ready)
        if board in self._states:
            self._refresh_axis(board)

    def on_axis_state(self, board, msg):
        """Keep the newest state of an ODrive board and judge its axis again."""
        self._states[board] = msg
        self._refresh_axis(board)

    def on_motor_command(self, msg):
        """Send every board its part of one arm/motor_command."""
        values = dict(zip(msg.name, (float(v) for v in msg.velocity), strict=False))
        if not self._zero_wait.passes(self._is_zero(values)):
            self._stop_boards()  # a restart is waiting for a zero command
            return
        self._send_all(values, self._age(msg.header.stamp))

    def tick(self):
        """Every start_retry_period: the silent axes, the start sequences and arm/state."""
        now = self._now()
        for axis, board in self._axis_boards.items():
            odrive = self._axes[axis]
            self._report(axis, board, odrive.check(now))
            start = odrive.start()
            if start is not None:
                self._commands[board].publish(self._axis_message(start))
            self._warn_unheard(board, now)
        for board in self._outputs.boards:
            self._note_ready(board, self._health_ready(board, now))
        self._publish_status()

    def stop(self):
        """Every board a stop, once, as the process ends."""
        for lock in self._locks.values():
            lock.brake(True)
        self._send_all({}, None)

    def _send_all(self, values, age):
        for board in self._outputs.boards:
            self._send_pair(board, values, age)
        for axis, board in self._axis_boards.items():
            self._send_axis(axis, board, values, age)

    def _send_pair(self, board, values, age):
        verdict = self._locks[board].check(self._outputs.zero(board, values), age)
        servo = None
        if verdict is Verdict.STOP:
            duties = (0.0, 0.0)
        elif verdict is Verdict.SEND:
            duties, servo = self._outputs.duties(board, values), self._outputs.servo(board, values)
            if duties is None:
                self._warn(f"{board}: a command value is not a number or outside -1 to 1")
                return
            if not self._health_ready(board, self._now()):
                self._warn(f"{board}: command dropped, the board is not ready")
                return
            duties = self._without_servo_refused(board, duties, servo)
        else:
            return
        self._publish_duties(board, duties, servo)

    def _without_servo_refused(self, board, duties, servo):
        """The duties, or a stop when the board has a servo, a motor is to move and no servo
        position came with it: the board is not told a position nobody chose. The reason is
        logged and shown in arm/state until a command without it follows."""
        if servo is not None or not self._outputs.has_servo(board) or not any(duties):
            if self._refused.pop(board, None) is not None:
                self._publish_status()
            return duties
        reason = "motor refused, the operator has not set the servo position yet"
        self._warn(f"{board}: {reason}")
        if board not in self._refused:
            self._refused[board] = reason
            self._publish_status()
        return (0.0, 0.0)

    def _publish_duties(self, board, duties, servo=None):
        """The duties of one board; a servo without a position holds."""
        if self._messages[board] == "stm32_servo":  # one motor and the servo
            msg = Stm32ServoBoardCommand(motor1=Stm32MotorCommand(duty=duties[0]))
            if servo is not None:
                msg.servo = float(servo)
        else:
            msg = Stm32BoardCommand(
                motor1=Stm32MotorCommand(duty=duties[0]), motor2=Stm32MotorCommand(duty=duties[1])
            )
        msg.header.stamp = self.get_clock().now().to_msg()
        self._commands[board].publish(msg)

    def _send_axis(self, axis, board, values, age):
        velocity = values.get(axis, 0.0)
        verdict = self._locks[board].check(velocity == 0.0, age)
        if verdict is Verdict.STOP:
            velocity = 0.0
        elif verdict is not Verdict.SEND:
            return
        refusal, command = self._axes[axis].command(AxisTarget(velocity=velocity), self._now())
        if refusal is Refusal.NONE:
            self._commands[board].publish(self._axis_message(command))
        else:
            self._warn(f"{board}: command refused, {refusal.value}")

    def _axis_message(self, command):
        msg = OdriveBoardCommand(
            requested_state=command.requested_state,
            control_mode=command.control_mode,
            input_mode=command.input_mode,
            input_velocity=command.input_velocity,
        )
        msg.header.stamp = self.get_clock().now().to_msg()
        return msg

    def _health_ready(self, board, now):
        found = self._health.get(board)
        if found is None:
            return False
        report, came = found
        return report.ready and now - came <= float(self._value("timing.health_timeout"))

    def _note_ready(self, board, ready):
        if self._was_ready.get(board, False) and not ready:
            self._locks[board].need_zero()
        self._was_ready[board] = ready

    def _refresh_axis(self, board):
        axis = next(a for a, b in self._axis_boards.items() if b == board)
        state = self._states[board]
        age = self._age(state.header.stamp)
        if age is None:
            return
        now = self._now()
        numbers = (
            state.axis_state == self._closed_loop
            and state.axis_error == 0
            and state.procedure_result == self._success
        )
        status = AxisStatus(state.axis_error, state.axis_state, state.procedure_result)
        said = numbers and self._health_ready(board, now)
        self._report(axis, board, self._axes[axis].status(status, said, now, age))

    def _report(self, axis, board, change):
        if change is Change.BECAME_READY:
            self.get_logger().info(f"{board} ready")
        elif change is Change.LOST_READY:
            self._locks[board].need_zero()
            status = self._axes[axis].last_status
            self._warn(
                f"{board} no longer ready: axis_state={status.state} axis_error={status.error} "
                f"procedure_result={status.result}"
            )

    def _warn_unheard(self, board, now):
        if board in self._states or board in self._warned:
            return
        if now - self._started >= float(self._value("timing.unheard_warning")):
            self._warned.add(board)
            self.get_logger().warn(f"no state of {board} yet, its commands stay refused")

    def _warn(self, text):
        """Log a warning at most once a second per text."""
        now = self._now()
        if now - self._said.get(text, -1e9) >= 1.0:
            self._said[text] = now
            self.get_logger().warn(text)

    def _publish_status(self):
        now = self._now()
        ready, waiting = [], []
        for board in self._outputs.boards:
            if self._health_ready(board, now):
                ready.append(board)
            else:
                waiting.append(f"{board}: {self._health_reason(board)}")
        for axis, board in self._axis_boards.items():
            if self._axes[axis].ready(now):
                ready.append(board)
            else:
                waiting.append(f"{board}: {self._axis_reason(axis, board)}")
        waiting += [f"{board}: {reason}" for board, reason in self._refused.items()]
        msg = ArmStatus(mode=self.mode, brake=self.brake, ready_boards=ready, waiting=waiting)
        msg.header.stamp = self.get_clock().now().to_msg()
        self._status_pub.publish(msg)

    def _health_reason(self, board):
        found = self._health.get(board)
        if found is None:
            return "no health yet"
        return found[0].reason or "no recent health"

    def _axis_reason(self, axis, board):
        found = self._health.get(board)
        if found is not None and not found[0].ready:
            return found[0].reason or "not ready"
        if board not in self._states:
            return "no state yet"
        return f"axis state {self._axes[axis].last_status.state}"


def main():
    """ros2 run rover_arm_control arm_boards."""
    NodeProcess.run(ArmBoardsNode, on_exit=ArmBoardsNode.stop)
