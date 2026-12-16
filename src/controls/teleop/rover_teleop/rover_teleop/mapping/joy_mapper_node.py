"""Joystick control: joy in, drive commands and arm intent out, calls on mode and brake services.

With drive_and_arm the drive and the arm are moved at once, each by its own controls; without it
the context button switches between them. With require_deadman the dead man button is held to
move. The sticks are shaped by a deadband and expo, and the command is limited in how fast it may
change. The brake button stops and releases, the mode button steps through the steering modes
once per press, the arm mode button asks for the next arm mode, and two buttons or one axis set
the drive speed scale. Each arm axis (as rover_msgs/ArmJog names them) is a stick axis, a pair of
buttons or a pair of triggers, and goes out as the operator's intent on arm/jog. Every number is a
parameter (config/devices/xbox.yaml), -1 disables it, and may change while the node runs.

With the dead man let go, or joy lost, the drive brakes to zero and the arm intent goes to zero
with its brake flag; a few zeros are sent and the node goes quiet. While the brake is on it sends
zero all the time.

Run: ros2 launch rover_teleop teleop.launch.py input:=joy
"""

from dataclasses import dataclass

from geometry_msgs.msg import Twist
from rcl_interfaces.msg import SetParametersResult
from rclpy.qos import qos_profile_sensor_data
from rover_node_kit.node.parameters import NodeParameters
from rover_node_kit.node.runner import NodeProcess
from rover_node_kit.values.slew_limiter import SlewLimiter
from sensor_msgs.msg import Joy

from rover_teleop.arm.arm_context import ArmContext
from rover_teleop.input.device_map import DeviceMap
from rover_teleop.input.joy_frame import JoyFrame
from rover_teleop.input.pad_control import PadControl
from rover_teleop.input.stale_input import StaleInput
from rover_teleop.mapping.operator_node import OperatorNode
from rover_teleop.shaping.axis_shaper import AxisShaper
from rover_teleop.shaping.dead_man import DeadMan
from rover_teleop.shaping.edge_detector import EdgeDetector
from rover_teleop.shaping.square_stick import SquareStick

DRIVE_AXES = ("vx", "vy", "wz")
AXES = (*DRIVE_AXES, "scale")
ARM = ArmContext.AXES
BUTTONS = ("deadman", "brake", "mode", "context", "scale_up", "scale_down", "arm_mode")
NUMBERS = (
    "accel",
    "decel",
    "stop_decel",
    "yaw_accel",
    "yaw_brake_factor",
    "deadband",
    "expo",
    "joy_timeout",
)
FLAGS = ("require_deadman", "drive_and_arm", "square_stick")
KINDS = (  # parameter prefix, controls
    ("axis", (*AXES, *ARM)),
    ("invert", (*AXES, *ARM)),
    ("button", BUTTONS),
    ("buttons", ARM),
    ("triggers", ARM),
)
STILL = (0.0, 0.0, 0.0)


@dataclass(frozen=True)
class PadSettings:
    """Everything the config files say about the joystick."""

    numbers: dict  # of NUMBERS
    device: DeviceMap
    arm_controls: dict  # arm axis: PadControl
    require_deadman: bool
    drive_and_arm: bool
    square_stick: bool


class JoyMapperNode(OperatorNode):
    """Turns sensor_msgs/Joy into the commands of the context in use, at update_rate.

    Example:
        node = JoyMapperNode(cli_args=TeleopFiles().cli_args("teleop_joy"))
    """

    def __init__(self, profile=None, **node_kwargs):
        super().__init__("teleop_joy", profile=profile, **node_kwargs)
        topic = self.read_setting("joy_topic")
        self._guard()
        self.edges = EdgeDetector()
        self.joy = StaleInput(1.0)
        self.limiters = [SlewLimiter(0.0, 0.0) for _ in DRIVE_AXES]
        self._use(self._pad(self.read_setting))
        self.targets = STILL  # shaped vx, vy, wz
        self.arm_targets = {}  # shaped deflection of each arm axis
        self.enabled = False
        self.create_subscription(Joy, topic, self.on_joy, qos_profile_sensor_data)
        self.wall_timer(self.dt, self.tick)
        self.add_on_set_parameters_callback(self._check_change)
        self.add_post_set_parameters_callback(self._take_change)

    @staticmethod
    def _pad(read):
        """The joystick's settings from read(name); ValueError when they do not fit together."""
        settings = {name: read(name) for name in NUMBERS}
        if settings["deadband"] >= 1.0 or settings["expo"] > 1.0:
            raise ValueError("parameter deadband must be below 1 and expo at most 1")
        for k in ARM:
            if len(read(f"buttons_{k}")) != 2 or len(read(f"triggers_{k}")) != 2:
                raise ValueError(f"buttons_{k} and triggers_{k} are pairs: plus, minus")
        return PadSettings(
            numbers=settings,
            device=DeviceMap(
                {k: read(f"axis_{k}") for k in AXES},
                {k: read(f"invert_{k}") for k in AXES},
                {k: read(f"button_{k}") for k in BUTTONS},
            ),
            arm_controls={
                k: PadControl(
                    read(f"axis_{k}"),
                    read(f"invert_{k}"),
                    tuple(read(f"buttons_{k}")),
                    tuple(read(f"triggers_{k}")),
                )
                for k in ARM
            },
            require_deadman=read("require_deadman"),
            drive_and_arm=read("drive_and_arm"),
            square_stick=read("square_stick"),
        )

    def _use(self, pad):
        """Work by these settings from now on. The ramps go on from the speed they are at."""
        self.settings, self.device = pad.numbers, pad.device
        self.arm_controls = pad.arm_controls
        self.drive_and_arm, self.square_stick = pad.drive_and_arm, pad.square_stick
        self.shaper = AxisShaper(pad.numbers["deadband"], pad.numbers["expo"])
        self.dead_man = DeadMan(pad.require_deadman)
        self.joy.timeout = pad.numbers["joy_timeout"]
        line, yaw = (pad.numbers["accel"], pad.numbers["decel"]), pad.numbers["yaw_accel"]
        for limiter in self.limiters[:2]:
            limiter.rate, limiter.decel_rate = line
        turn = self.limiters[2]
        turn.rate, turn.decel_rate = yaw, pad.numbers["yaw_brake_factor"] * yaw

    def _check_change(self, parameters):
        changed = {p.name: p.value for p in parameters}
        try:
            self._pad(lambda name: changed.get(name, self.get_parameter(name).value))
        except (ValueError, TypeError) as refused:
            return SetParametersResult(successful=False, reason=str(refused))
        return SetParametersResult(successful=True)

    def _take_change(self, parameters):
        """A moved control or a new dead man rule waits for centred sticks: what is pushed now may
        mean something else."""
        names = {p.name for p in parameters}
        self._use(self._pad(self.read_setting))
        if names - {*NUMBERS}:
            self.enabled = False
            self.targets, self.arm_targets = STILL, {}
            self.centre.close()

    def _guard(self):
        """Refuse a bad number, now and later, and a change of the joystick's topic."""
        names = [f"{kind}_{k}" for kind, keys in KINDS for k in keys]
        for name in (*NUMBERS, *names, *FLAGS):
            self.read_setting(name)
        NodeParameters.guard(self, list(NUMBERS), positive=("joy_timeout",), fixed=("joy_topic",))

    def on_joy(self, msg):
        """Act on the buttons that were pressed and keep the stick targets."""
        frame = JoyFrame.of(msg)
        self._buttons(frame)
        shape = self.shaper.shape
        drive = [self.device.axis(frame, k) for k in DRIVE_AXES]
        if self.square_stick:
            drive = SquareStick.drive(*drive)
        self.targets = tuple(shape(v) for v in drive)
        self.arm_targets = self._arm(frame)
        self.enabled = self.dead_man.allows(self.device, frame.buttons)
        self.edges.take(frame)
        self.joy.heard(self.wall_time())

    def _arm(self, frame):
        """The deflection of each arm axis."""
        return {k: c.value(frame, self.shaper.shape) for k, c in self.arm_controls.items()}

    def _buttons(self, frame):
        def pressed(key):
            return self.edges.newly_pressed(self.device, frame, key)

        # A stop button already down in the first message may stop the rover, but never releases it.
        if self.edges.pressed(self.device, frame, "brake") and (
            not self.edges.first or not self.brake
        ):
            self.toggle_brake()
        if pressed("context") and not self.drive_and_arm:
            self.toggle_context()
        if pressed("mode") and self.active_context == self.profile.name:
            self.request_next_mode()
        if pressed("arm_mode"):
            self.request_next_arm_mode()
        if pressed("scale_up"):
            self.change_scale(1)
        if pressed("scale_down"):
            self.change_scale(-1)
        if self.device.has_axis(frame, "scale"):
            self.speed.from_axis(self.device.axis(frame, "scale"))

    def _reset_limiters(self):
        for limiter in self.limiters:
            limiter.reset()

    def mode_changed(self):
        self._reset_limiters()

    def context_changed(self):
        self._reset_limiters()

    def brake_changed(self):
        self._reset_limiters()
        if self.stop_unsent:
            self.get_logger().error("STOP NOT SENT, sending again")
        else:
            self.get_logger().warn("BRAKE ON" if self.brake else "brake released")

    def tick(self):
        """Send one command from the latest targets, for the context in use or for both."""
        if self.drive_and_arm:
            self._tick_drive()
            self._tick_arm()
        elif self.active_context == self.arm_profile.name:
            self._tick_arm()
        else:
            self._tick_drive()

    def _may_move(self, centred):
        """True while joy is fresh, the dead man is held and, after a switch, input was centred."""
        centred_once = self.centre.passes(centred)
        return self.joy.fresh(self.wall_time()) and self.enabled and centred_once

    def _tick_arm(self):
        if self.brake:
            self.send_arm({})
            return
        driving = self._may_move(not any(self.arm_targets.values()))
        self.send_arm(self.arm_targets if driving else {}, engaged=driving, braking=not driving)

    def _tick_drive(self):
        if self.brake:
            self.send(Twist())
            return
        driving = self._may_move(not any(self.targets))
        targets = self.targets if driving else STILL
        # dead man let go or joy lost: stop harder than easing the stick back
        brake = None if driving else self.settings["stop_decel"]
        gains = self.gains()
        x, y, z = (target * self.full(gain) for target, gain in zip(targets, gains, strict=False))
        z = self.turn_for_travel(x, z)
        twist = Twist()
        twist.linear.x = self.limiters[0].step(x, self.dt, brake)
        twist.linear.y = self.limiters[1].step(y, self.dt, brake)
        # a jog rate is not ramped, the angle it integrates into is already smooth
        twist.angular.z = z if gains[2].jog else self.limiters[2].step(z, self.dt)
        self.send(twist, engaged=driving)


def main():
    NodeProcess.run(JoyMapperNode, on_exit=lambda node: node.send_stop())


if __name__ == "__main__":
    main()
