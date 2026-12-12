"""The bench window's ROS node: what it hears from the wheels and what it sends them."""

import time

from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rover_msgs.msg import CanFrame, WheelBoardState
from rover_node_kit.node.qos import LATCHED, STATE_SUB
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from std_srvs.srv import SetBool

# topics: rover_sensors and rover_actuators contract.yaml, configs/mobility/names.yaml
STATE, RX, TX, DUTY = "hw/drive/{}/wheel_state", "can/{}/rx", "can/{}/tx", "hw/drive/{}/duty"
SETPOINTS, EFFORT = "mobility/wheel_setpoints", "mobility/effort_cmd"
BRAKE, BRAKE_REQUEST = "safety/brake", "safety/brake_request"
# a busy link drops old samples instead of queueing them
SAMPLES = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
COMMANDS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)  # newest command only


class BenchNode(Node):
    """Feeds a WheelBook and publishes duties or setpoints for the window.

    Example:
        node = BenchNode(book, {"br": WheelFrames(config, "br")})
        node.send_duties({"br": (0.2, 0.0)})
    """

    def __init__(self, book, frames):
        super().__init__("bench_gui")
        self.book = book
        self.frames = frames
        self.brake = None  # None: not heard yet
        self.brake_answer = ""
        self._duty = {
            w: self.create_publisher(JointState, DUTY.format(w), COMMANDS) for w in frames
        }
        self._setpoints = self.create_publisher(JointState, SETPOINTS, 10)
        self._brake_client = self.create_client(SetBool, BRAKE_REQUEST)
        for wheel in frames:
            self.create_subscription(WheelBoardState, STATE.format(wheel), self._on_state, SAMPLES)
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
        if msg.wheel in self.frames:
            self.book.take_state(
                msg.wheel,
                msg.steer_angle,
                msg.drive_velocity,
                msg.drive_current,
                msg.steer_current,
                msg.flags,
                self._now(),
            )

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
        own = 1 if topic == SETPOINTS or topic.startswith("hw/drive/") else 0
        return max(0, self.count_publishers(topic) - own)

    def duty_blocker(self):
        """Why duties may not be sent now, or ""."""
        busy = [w for w in self.frames if self.others_publishing(DUTY.format(w))]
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
        """duties: {wheel: (drive, steer)}, each from -1 to 1."""
        stamp = self.get_clock().now().to_msg()
        for wheel, (drive, steer) in duties.items():
            msg = JointState()
            msg.header.stamp = stamp
            msg.name = [f"{wheel}_drive", f"{wheel}_steer"]
            msg.effort = [float(drive), float(steer)]
            self._duty[wheel].publish(msg)

    def send_setpoints(self, names, position, velocity):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(names)
        msg.position = [float(v) for v in position]
        msg.velocity = [float(v) for v in velocity]
        self._setpoints.publish(msg)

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
