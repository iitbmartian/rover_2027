"""The ROS node of the Bench: what it hears from the boards and what it sends them."""

import math
import time

from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rover_msgs.msg import (
    BoardHeartbeat,
    CanFrame,
    OdriveAxisCommand,
    OdriveAxisState,
    Stm32BoardCommand,
    Stm32BoardState,
)
from rover_node_kit.node.qos import LATCHED, STATE_SUB
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from std_srvs.srv import SetBool

from .bench_commands import AxisSpeed
from .board_book import BoardBook
from .board_forms import ODRIVE
from .wheel_book import BoardHealth, WheelBook, WheelText

# topics: rover_can_boards contract.yaml, configs/mobility/names.yaml
STATE, HEALTH, COMMAND = "hw/{}/state", "hw/{}/health", "hw/{}/command"
RX, TX = "can/{}/rx", "can/{}/tx"
READY, LIMIT_LEFT, LIMIT_RIGHT = 1, 2, 4  # bits of the flags that WheelBook keeps
SETPOINTS, EFFORT = "mobility/wheel_setpoints", "mobility/effort_cmd"
BRAKE, BRAKE_REQUEST = "safety/brake", "safety/brake_request"
# a busy link drops old samples instead of queueing them
SAMPLES = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
COMMANDS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)  # newest command only


class BenchNode(Node):
    """Keeps the newest readings of the boards and publishes their commands, or setpoints.

    forms: {board: BoardForm}. frames: {wheel: WheelFrames}: these boards also show their own
    frames (heartbeat reply, motors, limits). signs: CommandSigns of the wheels; arm_signs:
    ArmSigns, needed when there are other boards.

    Example:
        node = BenchNode(forms, {"br": WheelFrames(config, "br")}, CommandSigns.load(), arm_signs)
        node.send({"br": {"drive": 0.2, "steer": 0.0}, "wrist": {"motor1": 0.1, "motor2": 0.0}})
    """

    def __init__(self, forms, frames, signs, arm_signs=None):
        super().__init__("bench_gui")
        self.forms = forms
        self.book = WheelBook(tuple(frames))
        self.others = BoardBook({b: f for b, f in forms.items() if b not in frames})
        self.frames = frames
        self.signs, self.arm_signs = signs, arm_signs
        self._axes = {}
        self.ready = dict.fromkeys(frames, False)  # newest hw/<w>/health
        self.brake = None  # None: not heard yet
        self.brake_answer = ""
        # topic -> publisher, made with the first command: another bench window that is running
        # stops its wheels when it sees a second sender, so only looking must not make one
        self._senders = {}
        self._brake_client = self.create_client(SetBool, BRAKE_REQUEST)
        for wheel in frames:
            self.create_subscription(Stm32BoardState, STATE.format(wheel), self._on_state, SAMPLES)
            self.create_subscription(
                BoardHeartbeat,
                HEALTH.format(wheel),
                lambda msg, w=wheel: self._on_health(w, msg),
                LATCHED,
            )
            for pattern in (RX, TX):
                self.create_subscription(
                    CanFrame,
                    pattern.format(wheel),
                    lambda msg, w=wheel: self._on_frame(w, msg),
                    SAMPLES,
                )
        for board, form in forms.items():
            if board in frames:
                continue
            odrive = form.message == ODRIVE
            if odrive:
                self._axes[board] = AxisSpeed(arm_signs.odrive, arm_signs.of(board))
            self.create_subscription(
                OdriveAxisState if odrive else Stm32BoardState,
                STATE.format(board),
                lambda msg, b=board: self.others.take_state(b, msg, self._now()),
                SAMPLES,
            )
            self.create_subscription(
                BoardHeartbeat,
                HEALTH.format(board),
                lambda msg, b=board: self.others.take_health(b, msg, self._now()),
                LATCHED,
            )
        self.create_subscription(JointState, EFFORT, self._on_effort, SAMPLES)
        # the brake is latched or live: as rover_node_kit's BrakeFollower, hear both
        self.create_subscription(Bool, BRAKE, self._on_brake, STATE_SUB)
        self.create_subscription(Bool, BRAKE, self._on_brake, LATCHED)

    @staticmethod
    def _now():
        return time.monotonic()

    def _on_state(self, msg):
        if msg.board not in self.frames:
            return
        flags = READY if self.ready[msg.board] else 0
        flags |= LIMIT_LEFT if msg.motor1.limit1 == 1 else 0
        flags |= LIMIT_RIGHT if msg.motor1.limit2 == 1 else 0
        self.book.take_state(
            msg.board,
            self.signs.reading(f"{msg.board}_steer", msg.motor1.angle),
            self.signs.reading(f"{msg.board}_drive", msg.motor2.velocity),
            msg.motor2.current,
            msg.motor1.current,
            flags,
            self._now(),
        )

    def _on_health(self, wheel, msg):
        self.ready[wheel] = msg.ready
        health = BoardHealth(
            msg.ready,
            msg.reason,
            msg.last_age,
            msg.protocol_version,
            msg.config_hash,
            tuple(msg.flags),
        )
        self.book.take_health(wheel, health, self._now())

    def _on_frame(self, wheel, msg):
        try:
            frame = self.frames[wheel].decode(msg.type, bytes(msg.data[: msg.length]))
        except ValueError:
            return
        kind = type(frame).__name__
        take = {
            "HeartbeatReply": self.book.take_reply,
            "MotorsSent": self.book.take_sent,
            "LimitState": self.book.take_limit,
        }.get(kind)
        if take:
            take(wheel, frame, self._now())

    def _on_effort(self, msg):
        effort = dict(zip(msg.name, msg.effort, strict=False))
        for wheel in self.frames:
            drive, steer = effort.get(f"{wheel}_drive"), effort.get(f"{wheel}_steer")
            if drive is not None and steer is not None:
                self.book.take_effort(wheel, drive, steer, self._now())

    def _on_brake(self, msg):
        self.brake = bool(msg.data)

    def others_publishing(self, topic):
        """How many other nodes publish a topic."""
        return max(0, self.count_publishers(topic) - (topic in self._senders))

    def _sender(self, topic, kind, qos):
        if topic not in self._senders:
            self._senders[topic] = self.create_publisher(kind, topic, qos)
        return self._senders[topic]

    def names_publishing(self, topic):
        """The other nodes that publish a topic, for a person. Two windows share one name."""
        names = [i.node_name for i in self.get_publishers_info_by_topic(topic)]
        if topic in self._senders and self.get_name() in names:
            names.remove(self.get_name())
        return sorted(set(names))

    # -- readings --------------------------------------------------------------------------------
    def lines(self, board, now):
        """The readings of a board as text."""
        if board in self.frames:
            return WheelText.lines(self.book.view(board, now))
        return self.others.lines(board, now)

    def plots(self, board, now):
        """Up to two readings to draw, as (name, unit, value or None)."""
        if board not in self.frames:
            return self.others.plots(board, now)
        view = self.book.view(board, now)
        angle, speed = (None, None) if view.stale else (view.state.angle, view.state.speed)
        known = [v if v is not None and math.isfinite(v) else None for v in (angle, speed)]
        angle = None if known[0] is None else math.degrees(known[0])
        return (("angle", "deg", angle), ("speed", "rad/s", known[1]))

    def angle(self, wheel, now):
        """The fresh steering angle of a wheel, or None."""
        return self.book.angle(wheel, now)

    # -- why not ---------------------------------------------------------------------------------
    def blocker(self, board):
        """Why a board may not be commanded now, or ""."""
        topic = COMMAND.format(board)
        if self.others_publishing(topic):
            names = self.names_publishing(topic)
            if self.get_name() in names:
                return "another bench window is open (bench_gui.py, or rover up): close it"
            return (
                f"another node commands {board} ({', '.join(names)}): stop it first. "
                "Only the boards process may run"
            )
        if self.count_subscribers(topic) == 0:
            return f"no board node hears {board}: start the boards process first"
        return "" if board in self.frames else self.others.problem(board)

    def listening(self, board):
        """True once the node of a board has found this sender. What is sent before is lost."""
        odrive = self.forms[board].message == ODRIVE
        kind = OdriveAxisCommand if odrive else Stm32BoardCommand
        return self._sender(COMMAND.format(board), kind, COMMANDS).get_subscription_count() > 0

    def setpoint_blocker(self):
        """Why setpoints may not be sent now, or ""."""
        if self.others_publishing(SETPOINTS):
            return (
                "swerve_kinematics sends the setpoints: on the Pi run rover stack stop, "
                "then rover stack start loops"
            )
        if self.count_subscribers(SETPOINTS) == 0:
            return "no wheel_controller hears the setpoints: on the Pi run rover stack start loops"
        return ""

    def send(self, values):
        """values: {board: {box: value}}, positive as the contract says (a wheel: drive forward,
        steering left). The sign of each motor is put on here, as the controls do it."""
        stamp = self.get_clock().now().to_msg()
        for board, boxes in values.items():
            form = self.forms[board]
            if form.message == ODRIVE:
                self._send_axis(board, next(iter(boxes.values())), stamp)
                continue
            msg = Stm32BoardCommand()
            msg.header.stamp = stamp
            for box in form.boxes:
                duty = float(boxes[box.name]) * self._sign(board, box)
                getattr(msg, box.motor).duty = duty
            self._sender(COMMAND.format(board), Stm32BoardCommand, COMMANDS).publish(msg)

    def _sign(self, board, box):
        if board in self.frames:
            return self.signs.of(f"{board}_{box.name}")
        return self.arm_signs.of(board, box.motor)

    def _send_axis(self, board, speed, stamp):
        state = self.others.value(board, "axis_state", self._now())
        fields = self._axes[board].command(speed, state, self._now())
        if fields is None:
            return
        msg = OdriveAxisCommand(requested_state=-1, control_mode=-1, input_mode=-1)
        msg.input_position = msg.velocity_feedforward = msg.input_velocity = math.nan
        msg.header.stamp = stamp
        for name, value in fields.items():
            setattr(msg, name, float(value) if name == "input_velocity" else int(value))
        self._sender(COMMAND.format(board), OdriveAxisCommand, COMMANDS).publish(msg)

    def send_setpoints(self, names, position, velocity):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(names)
        msg.position = [float(v) for v in position]
        msg.velocity = [float(v) for v in velocity]
        self._sender(SETPOINTS, JointState, 10).publish(msg)

    def request_brake(self, engage):
        """Ask the brake node to engage (True) or release; the answer lands in brake_answer."""
        if not self._brake_client.service_is_ready():
            self.brake_answer = "the brake node is not running"
            return
        self.brake_answer = "asking..."
        future = self._brake_client.call_async(SetBool.Request(data=engage))
        future.add_done_callback(self._on_brake_answer)

    def _on_brake_answer(self, future):
        try:
            reply = future.result()
            self.brake_answer = reply.message or ("done" if reply.success else "refused")
        except Exception as error:  # shown to the person, never raised
            self.brake_answer = f"brake request failed: {error}"
