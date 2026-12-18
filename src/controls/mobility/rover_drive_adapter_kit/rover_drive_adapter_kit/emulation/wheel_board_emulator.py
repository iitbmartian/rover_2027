"""A simulator's stand in for the four wheel boards: duties in, board states and health out.

    wheel_boards --hw/<w>/command (Stm32BoardCommand)--> the emulator --> the simulated wheels
    the simulated wheels --> the emulator --hw/<w>/state, hw/<w>/health--> wheel_boards

The emulator speaks the topics of the real board nodes, so everything above it (wheel_controller,
wheel_boards) is the same on every target. A board's command is motor1 = steering duty and
motor2 = drive duty (configs/can/boards.yaml); a command older than command_timeout counts as zero
duty, as on the board. A state carries what the boards send, as raw sensor values (issue 164): per
motor the board time (ms modulo 64) and the quadrature count, and
for the steering the magnet angle in
counts from the front (positive to the left) and the rate in rad/s. The counts per turn are those of
rover_motors.yaml (encoders), so wheel_boards reads the angle and the speed back with its own
estimators. All are stamped with the sample time. The deadband, max_duty and signs of the wheel
boards
belong to wheel_boards.
"""

import math
from functools import partial

from rclpy.node import Node
from rover_drive_joints.joint_names import JOINTS
from rover_msgs.msg import BoardHeartbeat, Stm32BoardCommand, Stm32BoardState
from rover_node_kit.node.parameters import OVERRIDABLE, NodeParameters, RequiredSettings
from rover_node_kit.node.qos import LATCHED
from rover_node_kit.safety.freshness import Freshness
from rover_node_kit.values.numbers import Numbers
from rover_node_kit.values.rover_values import RoverValues
from rover_node_kit.values.wheels import WHEELS
from sensor_msgs.msg import JointState

from rover_drive_adapter_kit.emulation.joint_ingest import JointIngest
from rover_drive_adapter_kit.emulation.joint_map import JointMap

TURN = 2.0 * math.pi
BOARD_TIME_RANGE = 64  # ms: the board sends its clock in 6 bits
COUNT_RANGE = 65536  # a quadrature count is 16 bits
COMMAND_TOPIC = "hw/{w}/command"
STATE_TOPIC = "hw/{w}/state"
HEALTH_TOPIC = "hw/{w}/health"
# settings that the adapters had before wheel_boards took them
MOVED = (
    "effort_timeout",
    "deadband",
    "max_duty",
    "start_effort",
    "stop_effort",
    "source_timeout",
    "publish_on_new_data",
)


class WheelBoardEmulator(Node):
    """Node base of the simulator adapters.

    A subclass drives its simulated wheels from `duties()` (zero where a command is stale), fills
    pos (steering angle), vel (every joint's rate) and drive_pos, calls mark_new for the joints
    that have a new measurement and then publish_states. One that reads the simulator's
    JointState calls start_joint_state_ingest.

    Settings: update_rate (Hz of the subclass's own timer), command_timeout (s), health_period (s),
    feedback_topic (INGESTS_JOINT_STATES only) and joints.<joint>.name, topic, sign, scale, offset,
    field of the joint maps.

    Example:
        class EchoNode(WheelBoardEmulator):
            def step(self):
                self.vel.update(self.duties())
                self.mark_new(self.vel)
                self.publish_states()
    """

    # where a missing value belongs, a target names its own file
    SETTINGS_FILE = "the settings file of this target"
    # False: the target fills the joints itself, so it needs no feedback_topic
    INGESTS_JOINT_STATES = True
    # False: the subclass calls publish_states on its own timer, for a simulator that reports
    # faster than the states are wanted
    PUBLISH_ON_INGEST = True

    def __init__(self, name, joint_defaults=None, **node_kwargs):
        super().__init__(name, **OVERRIDABLE, **node_kwargs)
        for key in MOVED:
            if self.has_parameter(key):
                raise ValueError(
                    f"parameter {key} of {name} moved to the wheel_boards block of the same file"
                )
        self.encoders = RoverValues.motors()["encoders"]
        limits = RoverValues.plausible_limits()  # rover_description/config/rover_motors.yaml
        self.max_angle, self.max_speed = limits["max_joint_angle"], limits["max_joint_speed"]
        required = RequiredSettings(self, self.SETTINGS_FILE).read
        self.rate = float(required("update_rate"))
        self.command_timeout = float(required("command_timeout"))
        self.health_period = float(required("health_period"))
        names = ["update_rate", "command_timeout", "health_period"]
        NodeParameters.guard(self, names, positive=names, fixed=names)
        default_topic = required("feedback_topic") if self.INGESTS_JOINT_STATES else None
        self._read_joint_maps(default_topic, joint_defaults or {})
        self.pos, self.vel, self.drive_pos, self.src_time = {}, {}, {}, {}
        self.new_joints = set()
        self.new_data = False
        self._duty = dict.fromkeys(JOINTS, 0.0)
        self._duty_time = {}  # wheel -> when its command arrived
        self._stamp = {}  # wheel -> stamp of its command
        self.state_pubs = {
            w: self.create_publisher(Stm32BoardState, STATE_TOPIC.format(w=w), 10) for w in WHEELS
        }
        self.health_pub = {
            w: self.create_publisher(BoardHeartbeat, HEALTH_TOPIC.format(w=w), LATCHED)
            for w in WHEELS
        }
        for wheel in WHEELS:
            self.create_subscription(
                Stm32BoardCommand,
                COMMAND_TOPIC.format(w=wheel),
                partial(self._take_command, wheel=wheel),
                10,
            )
        self.publish_health()
        self.create_timer(self.health_period, self.publish_health)

    def _read_joint_maps(self, default_topic, joint_defaults):
        self.maps = {}
        for joint in JOINTS:
            settings = {"name": joint, "topic": default_topic}
            settings.update(joint_defaults.get(joint, {}))
            settings.update(NodeParameters.group(self, f"joints.{joint}"))
            for key in ("sign", "scale", "offset"):
                if key in settings and not math.isfinite(float(settings[key])):
                    raise ValueError(f"parameter joints.{joint}.{key} must be a finite number")
            self.maps[joint] = JointMap(joint, **settings)

    # -- commands in -------------------------------------------------------------
    def _take_command(self, msg, wheel):
        for joint, motor in ((f"{wheel}_steer", msg.motor1), (f"{wheel}_drive", msg.motor2)):
            duty = motor.duty
            self._duty[joint] = Numbers.clamp(duty, -1.0, 1.0) if math.isfinite(duty) else 0.0
        self._duty_time[wheel] = self.get_clock().now()
        self._stamp[wheel] = msg.header.stamp
        self.on_command(msg.header.stamp)

    def on_command(self, stamp):
        """A board command arrived, made at `stamp`. A subclass reacts here."""

    def duties(self):
        """The duty of each of the eight joints, -1 to 1 in the sense of the joint; zero where the
        board's command is older than command_timeout."""
        now = self.get_clock().now()
        fresh = {
            wheel: Freshness.fresh(now, self._duty_time.get(wheel), self.command_timeout)
            for wheel in WHEELS
        }
        return {j: self._duty[j] if fresh[j.split("_")[0]] else 0.0 for j in JOINTS}

    def command_stamp(self):
        """The stamp that every wheel's newest command shares, None while they differ."""
        stamps = {(s.sec, s.nanosec) for s in self._stamp.values()}
        if len(self._stamp) < len(WHEELS) or len(stamps) != 1:
            return None
        return next(iter(self._stamp.values()))

    # -- states out --------------------------------------------------------------
    def start_joint_state_ingest(self, qos=10):
        """Subscribe every topic the joint maps name."""
        topics = sorted({m.topic for m in self.maps.values()})
        for topic in topics:
            self.create_subscription(JointState, topic, lambda m, t=topic: self.ingest(t, m), qos)
        self.get_logger().info(f"joints from {topics}")

    def ingest(self, topic, msg):
        """Take a JointState of the simulator, and publish the states it completes."""
        JointIngest(self).take(topic, msg)
        if self.PUBLISH_ON_INGEST:
            self.publish_states()

    def mark_new(self, joints):
        """These joints have a new measurement."""
        self.new_joints.update(joints)

    def publish_states(self):
        """One state per wheel that has new joints and both of its values."""
        joints, self.new_joints = self.new_joints, set()
        for wheel in WHEELS:
            steer, drive = f"{wheel}_steer", f"{wheel}_drive"
            if not {steer, drive} & joints or steer not in self.pos or drive not in self.vel:
                continue
            self.state_pubs[wheel].publish(self._state(wheel, steer, drive))

    def _state(self, wheel, steer, drive):
        sample = max(
            (self.src_time[j] for j in (steer, drive) if j in self.src_time),
            key=lambda t: t.nanoseconds,
            default=self.get_clock().now(),
        ).to_msg()
        msg = Stm32BoardState(board=wheel, frame="motor1_sensors")
        msg.header.stamp = sample
        board_time = float((sample.sec * 1000 + sample.nanosec // 1_000_000) % BOARD_TIME_RANGE)
        for motor in (msg.motor1, msg.motor2):
            motor.stamp = sample
            motor.angle = motor.angle_range = motor.velocity = motor.current = math.nan
            motor.magnet = motor.magnet_range = motor.rate = math.nan
            motor.limit1 = motor.limit2 = 0
            motor.board_time = board_time
            motor.board_time_range = float(BOARD_TIME_RANGE)
            motor.encoder_range = float(COUNT_RANGE)
        steer_angle = float(self.pos[steer])
        magnet_turn = self.encoders["steer_mag_counts_per_rev"]
        msg.motor1.magnet = float(round(steer_angle / TURN * magnet_turn) % magnet_turn)
        msg.motor1.magnet_range = float(magnet_turn)
        msg.motor1.rate = float(self.vel.get(steer, 0.0))
        msg.motor1.encoder = self._count(steer_angle, self.encoders["steer_quad_counts_per_rev"])
        drive_angle = float(self.drive_pos.get(drive, 0.0))
        msg.motor2.encoder = self._count(drive_angle, self.encoders["drive_ticks_per_rev"])
        return msg

    @staticmethod
    def _count(angle, counts_per_turn):
        """The free running quadrature count of an angle, wrapped at COUNT_RANGE."""
        return float(round(angle / TURN * counts_per_turn) % COUNT_RANGE)

    def publish_health(self):
        """Every board is ready while the node runs."""
        stamp = self.get_clock().now().to_msg()
        for wheel in WHEELS:
            msg = BoardHeartbeat(board=wheel, ready=True, restarted=0)
            msg.header.stamp = stamp
            msg.heartbeat_delay = msg.last_age = math.nan
            msg.protocol_version = -1
            msg.config_hash = -1
            self.health_pub[wheel].publish(msg)
