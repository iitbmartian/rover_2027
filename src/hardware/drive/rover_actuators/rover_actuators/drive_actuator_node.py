"""The real rover, command side: efforts to drive_command.

rover_can and rover_actuators own the sent frames (docs/INTERFACE.md). With send_on_arrival a new
effort is sent at once, two sends at least min_send_interval apart, and the last effort is repeated
at update_rate once none arrived for repeat_after. An e-stop that engages is sent at once. Without
send_on_arrival only the timer sends, at update_rate. With every send the effort that went to the
motors is published on mobility/applied_effort, for the feedback of rover_sensors' drive_sensor.

backend: dryrun only logs the commands.
"""

from rclpy.node import Node
from rover_drive_adapter.command.effort_intake import EffortIntake
from rover_drive_adapter.joints.joint_names import JOINTS
from rover_drive_adapter.messages.joint_state_msg import JointStateMsg
from rover_msgs.msg import DriveCommand
from rover_node_kit.node.parameters import OVERRIDABLE, NodeParameters
from rover_node_kit.node.runner import NodeProcess
from rover_node_kit.safety.estop_follower import EstopFollower
from rover_node_kit.values.wheels import CAN_ORDER, WheelOrder
from sensor_msgs.msg import JointState

from rover_actuators.pacer import SendPacer
from rover_actuators.protocol import PWM_FIELD_MAX, duty_to_dir_pwm

DEFAULTS = {"pwm_max": PWM_FIELD_MAX}
TOPICS = {  # as in rover_can config/can_topics.yaml
    "command_topic": "drive_command",
    "applied_effort_topic": "mobility/applied_effort",
}


class DriveActuatorNode(EffortIntake, Node):
    # keys of joints.<joint>: here the direction of a motor is its invert, not a cmd_sign
    JOINT_KEYS = ("deadband", "invert")
    # the gate of the duty (see EffortIntake): the same values as real_drive.yaml
    DEFAULT_START_EFFORT = 0.01
    DEFAULT_STOP_EFFORT = 0.005
    DEADBAND = 0.05
    MAX_DUTY = 0.9

    def __init__(self, **node_kwargs):
        super().__init__("drive_actuator", **OVERRIDABLE, **node_kwargs)

        def p(name, default):
            return NodeParameters.read(self, name, default)

        self.rate = float(p("update_rate", 100.0))
        NodeParameters.guard(
            self, ["update_rate"], positive=("update_rate",), fixed=("update_rate",)
        )
        for joint in JOINTS:
            p(f"joints.{joint}.invert", False)  # directions.yaml
        for name in sorted(NodeParameters.group(self, "joints")):
            if name.split(".")[0] not in JOINTS:
                raise ValueError(f"parameter joints.{name}: no such joint, one of {list(JOINTS)}")
        joints = {j: NodeParameters.group(self, f"joints.{j}") for j in JOINTS}
        signs = {}
        for joint, settings in joints.items():
            for key in sorted(set(settings) - set(self.JOINT_KEYS)):
                why = ", set invert in directions.yaml" if key == "cmd_sign" else ""
                raise ValueError(
                    f"parameter joints.{joint}.{key} is not a setting of this node{why}"
                )
            invert = settings.pop("invert")
            if not isinstance(invert, bool):
                raise ValueError(f"parameter joints.{joint}.invert must be true or false")
            signs[joint] = -1.0 if invert else 1.0
        NodeParameters.guard(self, [], fixed=tuple(f"joints.{j}.invert" for j in JOINTS))
        self.cmd_sign = self.init_effort(joints, signs)
        self.backend = p("backend", "elec")
        if self.backend not in ("elec", "dryrun"):
            raise ValueError(f"parameter backend must be elec or dryrun, got {self.backend!r}")
        self.order = WheelOrder.check(p("command_order", list(CAN_ORDER)), "command_order")
        for name, default in DEFAULTS.items():
            p(name, default)
        NodeParameters.guard(
            self,
            list(DEFAULTS),
            positive=tuple(DEFAULTS),
            fixed=tuple(DEFAULTS) + ("backend", "command_order"),
        )
        self.pwm_max = int(self.get_parameter("pwm_max").value)
        if not 1 <= self.pwm_max <= PWM_FIELD_MAX:  # the wheel boards' pwm field is one byte
            raise ValueError(f"parameter pwm_max must be 1..{PWM_FIELD_MAX}")
        self.estop = False
        self.estop_brake = bool(p("estop_brake", True))
        self.applied = {}  # the effort last sent to the motors

        self.stopped = False  # exiting: nothing but zeros from now on
        self._init_pacing(p)

        topics = {name: p(name, default) for name, default in TOPICS.items()}
        EstopFollower(self, self.on_estop)
        self.applied_pub = self.create_publisher(JointState, topics["applied_effort_topic"], 10)
        self.cmd_pub = None
        if self.backend == "elec":
            self.cmd_pub = self.create_publisher(DriveCommand, topics["command_topic"], 10)
            self.get_logger().info(f"commands to {topics['command_topic']} in order {self.order}")
        else:
            self.get_logger().warn("backend = dryrun: commands are only logged")
        self.timer = self.create_timer(1.0 / self.rate, self.step)

    def _init_pacing(self, p):
        period = 1.0 / self.rate
        self.on_arrival = p("send_on_arrival", True)
        if not isinstance(self.on_arrival, bool):
            raise ValueError("parameter send_on_arrival must be true or false")
        min_interval = float(p("min_send_interval", 0.8 * period))
        repeat_after = float(p("repeat_after", 2.0 * period))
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

    def commands(self, u):
        """(drive_dir, drive_pwm, steer_dir, steer_pwm), each in command_order."""
        out = ([], [], [], [])
        for wheel in self.order:
            for joint, (di, pi) in ((f"{wheel}_drive", (0, 1)), (f"{wheel}_steer", (2, 3))):
                effort = 0.0 if self._cut() else u[joint]
                duty = self.duty(joint, self.cmd_sign[joint] * effort)
                direction, pwm = duty_to_dir_pwm(duty, self.pwm_max)
                out[di].append(direction)
                out[pi].append(pwm)
        return out

    def send(self, u):
        if self.stopped:
            u = dict.fromkeys(JOINTS, 0.0)
        self.applied = {j: 0.0 if self._cut() else u[j] for j in JOINTS}
        drive_dir, drive_pwm, steer_dir, steer_pwm = self.commands(u)
        stamp = self.get_clock().now().to_msg()
        if self.cmd_pub is None:
            self.get_logger().info(
                f"drive_command (order {self.order}) drive {drive_dir} {drive_pwm} "
                f"steer {steer_dir} {steer_pwm}",
                throttle_duration_sec=1.0,
            )
        else:
            msg = DriveCommand()
            msg.header.stamp = stamp
            msg.drive_direction, msg.drive_pwm = drive_dir, drive_pwm
            msg.explicit_direction, msg.explicit_pwm = steer_dir, steer_pwm
            self.cmd_pub.publish(msg)
        self.applied_pub.publish(
            JointStateMsg.make(stamp, JOINTS, effort=[self.applied[j] for j in JOINTS])
        )

    def _cut(self):
        """With estop_brake the controller's braking effort passes, else an e-stop gives zero."""
        return self.estop and not self.estop_brake

    def on_estop(self, engaged):
        changed, self.estop = engaged != self.estop, engaged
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
