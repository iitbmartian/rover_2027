"""The bench window's ROS node: what it hears from the wheels and what it sends them."""

import time

from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rover_msgs.msg import BoardHeartbeat, CanFrame, Stm32BoardCommand, Stm32BoardState
from rover_node_kit.node.qos import LATCHED, STATE_SUB
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from std_srvs.srv import SetBool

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
    """Feeds a WheelBook and publishes board commands or setpoints for the window.

    Example:
        node = BenchNode(book, {"br": WheelFrames(config, "br")}, CommandSigns.load())
        node.send_duties({"br": (0.2, 0.0)})
    """

    def __init__(self, book, frames, signs):
        super().__init__("bench_gui")
        self.book = book
        self.frames = frames
        self.signs = signs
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

    def duty_blocker(self):
        """Why duties may not be sent now, or ""."""
        busy = [w for w in self.frames if self.others_publishing(COMMAND.format(w))]
        if busy and self.get_name() in self.names_publishing(COMMAND.format(busy[0])):
            return "another bench window is open (bench_gui.py, or rover up elsewhere): close it"
        if busy:
            return (
                f"another node sends the duty of {', '.join(busy)} (mobility?): "
                "on the Pi run ~/rover.sh stop, then ~/rover.sh start boards"
            )
        return ""

    def setpoint_blocker(self):
        """Why setpoints may not be sent now, or ""."""
        if self.others_publishing(SETPOINTS):
            return (
                "swerve_kinematics sends the setpoints: on the Pi run ~/rover.sh stop, "
                "then ~/rover.sh start loops"
            )
        if self.count_subscribers(SETPOINTS) == 0:
            return "no wheel_controller hears the setpoints: on the Pi run ~/rover.sh start loops"
        return ""

    def send_duties(self, duties):
        """duties: {wheel: (drive, steer)}, each from -1 to 1 as the contract says (drive forward,
        steering left). Motor 1 of the board steers and motor 2 drives, with the sign of
        wheel_boards."""
        stamp = self.get_clock().now().to_msg()
        for wheel, (drive, steer) in duties.items():
            msg = Stm32BoardCommand()
            msg.header.stamp = stamp
            msg.motor1.duty = float(steer) * self.signs.of(f"{wheel}_steer")
            msg.motor2.duty = float(drive) * self.signs.of(f"{wheel}_drive")
            self._sender(COMMAND.format(wheel), Stm32BoardCommand, COMMANDS).publish(msg)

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
