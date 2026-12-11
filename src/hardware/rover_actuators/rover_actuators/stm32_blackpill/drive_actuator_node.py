"""The real rover, command side: efforts to the duty of the wheel boards (hw/drive/{w}/duty).

Each wheel board has its duty topic, a JointState of its two joints, which its actuator node
(fr_actuator, ...) sends on (docs/INTERFACE.md). All eight duties are checked before any of the four
is sent (WheelDuties): one missing or bad value sends none, and no applied effort either. With
send_on_arrival a new effort is sent at once, two sends at least min_send_interval apart, and the
last effort is repeated at update_rate
once none arrived for repeat_after. A brake that engages is sent at once. Without send_on_arrival
only the timer sends, at update_rate. Unless every wheel board is healthy in can/health, the duty is
zero (BoardStop). With every send the effort that went to the motors is published on
mobility/applied_effort, for the feedback of rover_sensors' drive_sensor.

The duty topics keep duty_depth messages (1: latest wins): a slow reader gets the newest duty.
The pacer (send_pacer.py) holds at most one effort back.

backend: dryrun only logs the commands.
"""

from functools import partial

from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rover_drive_adapter_kit.command.effort_intake import EffortIntake
from rover_drive_joints.joint_names import JOINTS
from rover_drive_joints.messages.joint_state_msg import JointStateMsg
from rover_msgs.msg import CanHealth
from rover_node_kit.node.parameters import OVERRIDABLE, NodeParameters, RequiredSettings
from rover_node_kit.node.runner import NodeProcess
from rover_node_kit.safety.brake_follower import BrakeFollower
from sensor_msgs.msg import JointState

from rover_actuators.stm32_blackpill.board_stop import BoardStop
from rover_actuators.stm32_blackpill.send_pacer import SendPacer
from rover_actuators.stm32_blackpill.wheel_duties import WheelDuties

TOPICS = ("duty_topic", "health_topics", "applied_effort_topic")
TOPICS_FILE = "config/can_topics.yaml of rover_can"


class DriveActuatorNode(EffortIntake, Node):
    """The node drive_actuator: efforts in, duty out, zero while a wheel board is not healthy.

    Example:
        node = DriveActuatorNode()  # settings: real_drive.yaml, the two owners, can_topics.yaml
        rclpy.spin(node)
    """

    # keys of joints.<joint>: which way a motor turns is set on its board (configs/boards)
    JOINT_KEYS = ("deadband",)
    SETTINGS_FILE = "configs/mobility/targets/real_drive.yaml, board_health.yaml"

    def __init__(self, **node_kwargs):
        super().__init__("drive_actuator", **OVERRIDABLE, **node_kwargs)

        p = RequiredSettings(self, self.SETTINGS_FILE).read
        self.rate = float(p("update_rate"))
        self.duty_depth = int(p("duty_depth"))
        read_at_start = ("update_rate", "duty_depth")
        NodeParameters.guard(self, list(read_at_start), positive=read_at_start, fixed=read_at_start)
        for name in sorted(NodeParameters.group(self, "joints")):
            if name.split(".")[0] not in JOINTS:
                raise ValueError(f"parameter joints.{name}: no such joint, one of {list(JOINTS)}")
        joints = {j: NodeParameters.group(self, f"joints.{j}") for j in JOINTS}
        for joint, settings in joints.items():
            for key in sorted(set(settings) - set(self.JOINT_KEYS)):
                raise ValueError(f"parameter joints.{joint}.{key} is not a setting of this node")
        self.init_effort(joints, dict.fromkeys(JOINTS, 1.0))
        self.backend = p("backend")
        if self.backend not in ("elec", "dryrun"):
            raise ValueError(f"parameter backend must be elec or dryrun, got {self.backend!r}")
        NodeParameters.guard(self, [], fixed=("backend",))
        self.brake = False
        self.brake_hold = bool(p("brake_hold"))
        self.applied = {}  # the effort last sent to the motors

        self.stopped = False  # exiting: nothing but zeros from now on
        self._init_pacing(p)
        self._init_board_stop(p)

        name_of = RequiredSettings(self, TOPICS_FILE).read
        topics = {name: name_of(name) for name in TOPICS}
        BrakeFollower(self, self.on_brake)
        self.applied_pub = self.create_publisher(JointState, topics["applied_effort_topic"], 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for topic in topics["health_topics"]:
            self.create_subscription(
                CanHealth, topic, partial(self.on_health, source=topic), latched
            )
        self.duties = WheelDuties(topics["duty_topic"])
        self.duty_pubs = None
        if self.backend == "elec":
            self.duty_pubs = {
                w: self.create_publisher(JointState, topic, self.duty_depth)
                for w, topic in self.duties.topics.items()
            }
        else:
            self.get_logger().warn("backend = dryrun: commands are only logged")
        self.timer = self.create_timer(1.0 / self.rate, self.step)

    def _init_board_stop(self, p):
        required = p("require_health")
        timeout = float(p("health_timeout"))
        if not isinstance(required, bool):
            raise ValueError("parameter require_health must be true or false")
        names = ["health_timeout"]
        NodeParameters.guard(self, names, positive=names, fixed=(*names, "require_health"))
        self.board_stop = BoardStop(required, timeout)

    def on_health(self, msg, source=""):
        """can_manager's report. A board that stops answering is acted on at once."""
        now = self._seconds()
        was = self.board_stop.blocked(now)
        self.board_stop.take(msg.boards, now, source)
        blocked = self.board_stop.blocked(now)
        if blocked and not was:
            self.get_logger().warn(f"drive stopped: {blocked}")
            if self.on_arrival:
                self._send_paced()

    def _init_pacing(self, p):
        period = 1.0 / self.rate
        self.on_arrival = p("send_on_arrival")
        if not isinstance(self.on_arrival, bool):
            raise ValueError("parameter send_on_arrival must be true or false")
        min_interval = float(p("min_send_interval"))
        repeat_after = float(p("repeat_after"))
        names = ["min_send_interval", "repeat_after"]
        NodeParameters.guard(self, names, positive=names, fixed=(*names, "send_on_arrival"))
        if not 0.0 < min_interval <= period:
            raise ValueError(f"parameter min_send_interval must be above 0, at most {period:g} s")
        if not period <= repeat_after <= self.effort_timeout:
            raise ValueError(
                f"parameter repeat_after must be {period:g} s to effort_timeout "
                f"{self.effort_timeout:g} s"
            )
        self.pacer = SendPacer(min_interval, period, repeat_after)

    def step(self):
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

    def _seconds(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _arm(self, now):
        self.timer.timer_period_ns = int(self.pacer.wait(now) * 1e9)
        self.timer.reset()

    def send(self, u):
        if self.stopped or self._cut() or self.board_stop.blocked(self._seconds()):
            u = dict.fromkeys(JOINTS, 0.0)
        duty = {j: self.duty(j, u[j]) for j in JOINTS}
        problem = WheelDuties.problem(duty)
        if problem:
            self.get_logger().error(f"no duty sent: {problem}", throttle_duration_sec=1.0)
            return
        self.applied = dict(u)
        stamp = self.get_clock().now().to_msg()
        if self.duty_pubs is None:
            self.get_logger().info(
                f"duty ({' '.join(JOINTS)}) {[round(duty[j], 3) for j in JOINTS]}",
                throttle_duration_sec=1.0,
            )
        else:
            for wheel, (names, values) in WheelDuties.split(duty).items():
                self.duty_pubs[wheel].publish(JointStateMsg.make(stamp, names, effort=values))
        self.applied_pub.publish(
            JointStateMsg.make(stamp, JOINTS, effort=[self.applied[j] for j in JOINTS])
        )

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


def main():
    NodeProcess.run(DriveActuatorNode, DriveActuatorNode.stop_motors, NodeProcess.events_executor)
