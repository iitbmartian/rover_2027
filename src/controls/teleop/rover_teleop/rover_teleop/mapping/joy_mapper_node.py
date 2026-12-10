"""Joystick control: joy in, drive and arm commands, the mode out, and calls on the e-stop service.

With drive_and_arm the drive and the arm are moved at once, each by its own controls; without it
the context button switches between them. With require_deadman the dead man button is held to
move. The sticks are shaped by a deadband and expo, and the command is limited in how fast it may
change. The e-stop button stops and releases, the mode button steps through the steering modes
once per press, and two buttons or one axis set the speed scale. An arm control is a stick axis, a
pair of buttons or a pair of triggers; the wrist is moved as a rotation and a tilt, mixed into its
two motors. Every number is a parameter (config/devices/xbox.yaml), -1 disables it.

With the dead man let go, or joy lost, the command brakes to zero, a few zeros are sent and the
node goes quiet. While the e-stop is on it sends zero all the time.

Run: ros2 launch rover_teleop teleop.launch.py input:=joy
"""

from geometry_msgs.msg import Twist
from rclpy.qos import qos_profile_sensor_data
from rover_node_kit.node.parameters import NodeParameters
from rover_node_kit.node.qos import LATCHED
from rover_node_kit.node.runner import NodeProcess
from sensor_msgs.msg import Joy
from std_msgs.msg import String

from rover_teleop.arm.arm_context import ArmContext
from rover_teleop.input.device_map import DeviceMap
from rover_teleop.input.joy_frame import JoyFrame
from rover_teleop.input.pad_control import PadControl, WristMix
from rover_teleop.input.stale_input import StaleInput
from rover_teleop.mapping.operator_node import OperatorNode
from rover_teleop.shaping.axis_shaper import AxisShaper
from rover_teleop.shaping.dead_man import DeadMan
from rover_teleop.shaping.edge_detector import EdgeDetector
from rover_teleop.shaping.slew_limiter import SlewLimiter
from rover_teleop.shaping.square_stick import SquareStick

DRIVE_AXES = ("vx", "vy", "wz")
AXES = (*DRIVE_AXES, "scale")
WRIST = ("wrist_rotate", "wrist_tilt")  # mixed into wrist_l and wrist_r by WristMix
ARM = (*(joint.name for joint in ArmContext.JOINTS), *WRIST)
BUTTONS = ("deadman", "estop", "mode", "context", "scale_up", "scale_down", "arm_mode")
ARM_MODES = ("joint", "ik")  # what the arm mode button steps through, announced on arm_mode_topic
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
FLAGS = ("require_deadman", "drive_and_arm", "wrist_tilt_same_way", "square_stick")
KINDS = (  # parameter prefix, controls
    ("axis", (*AXES, *ARM)),
    ("invert", (*AXES, *ARM)),
    ("button", BUTTONS),
    ("buttons", ARM),
    ("triggers", ARM),
)
STILL = (0.0, 0.0, 0.0)


class JoyMapperNode(OperatorNode):
    """Turns sensor_msgs/Joy into the commands of the context in use, at update_rate.

    Example:
        node = JoyMapperNode(cli_args=TeleopFiles().cli_args("teleop_joy"))
    """

    def __init__(self, profile=None, **node_kwargs):
        super().__init__("teleop_joy", profile=profile, **node_kwargs)
        read = self.read_setting
        self.settings = {name: read(name) for name in NUMBERS}
        self.device = DeviceMap(
            {k: read(f"axis_{k}") for k in AXES},
            {k: read(f"invert_{k}") for k in AXES},
            {k: read(f"button_{k}") for k in BUTTONS},
        )
        self.arm_controls = {
            k: PadControl(
                read(f"axis_{k}"),
                read(f"invert_{k}"),
                tuple(read(f"buttons_{k}")),
                tuple(read(f"triggers_{k}")),
            )
            for k in ARM
        }
        require_deadman, topic = read("require_deadman"), read("joy_topic")
        arm_mode_topic = read("arm_mode_topic")
        self.drive_and_arm = read("drive_and_arm")
        self.square_stick = read("square_stick")
        self.wrist = WristMix(read("wrist_tilt_same_way"))
        self._guard()
        self.shaper = AxisShaper(self.settings["deadband"], self.settings["expo"])
        self.dead_man = DeadMan(require_deadman)
        self.edges = EdgeDetector()
        self.joy = StaleInput(self.settings["joy_timeout"])
        accel, decel, yaw = (
            self.settings["accel"],
            self.settings["decel"],
            self.settings["yaw_accel"],
        )
        self.limiters = [
            SlewLimiter(accel, decel),
            SlewLimiter(accel, decel),
            SlewLimiter(yaw, self.settings["yaw_brake_factor"] * yaw),
        ]
        self.targets = STILL  # shaped vx, vy, wz
        self.arm_targets = {}  # shaped deflection of each arm joint
        self.enabled = False
        self.arm_mode = ARM_MODES[0]
        self._arm_mode_out = self.create_publisher(String, arm_mode_topic, LATCHED)
        self._announce_arm_mode()
        self.create_subscription(Joy, topic, self.on_joy, qos_profile_sensor_data)
        self.wall_timer(self.dt, self.tick)

    def _guard(self):
        """Refuse a bad number now and a change of any joystick setting while running."""
        fixed = (*NUMBERS, *(f"{kind}_{k}" for kind, keys in KINDS for k in keys))
        NodeParameters.guard(
            self,
            list(NUMBERS),
            positive=("joy_timeout",),
            fixed=(*fixed, *FLAGS, "joy_topic", "arm_mode_topic"),
        )
        if self.settings["deadband"] >= 1.0 or self.settings["expo"] > 1.0:
            raise ValueError("parameter deadband must be below 1 and expo at most 1")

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
        """The deflection of each arm joint, the wrist rotation and tilt mixed into its motors."""
        value = {k: c.value(frame, self.shaper.shape) for k, c in self.arm_controls.items()}
        left, right = self.wrist.motors(value.pop("wrist_rotate"), value.pop("wrist_tilt"))
        value["wrist_l"] = max(-1.0, min(1.0, value["wrist_l"] + left))
        value["wrist_r"] = max(-1.0, min(1.0, value["wrist_r"] + right))
        return value

    def _buttons(self, frame):
        def pressed(key):
            return self.edges.newly_pressed(self.device, frame, key)

        # A stop button already down in the first message may stop the rover, but never releases it.
        if self.edges.pressed(self.device, frame, "estop") and (
            not self.edges.first or not self.estop
        ):
            self.toggle_estop()
        if pressed("context") and not self.drive_and_arm:
            self.toggle_context()
        if pressed("mode") and self.active_context == self.profile.name:
            self.request_next_mode()
        if pressed("arm_mode"):
            self.toggle_arm_mode()
        if pressed("scale_up"):
            self.change_scale(1)
        if pressed("scale_down"):
            self.change_scale(-1)
        if self.device.has_axis(frame, "scale"):
            self.speed.from_axis(self.device.axis(frame, "scale"))

    def toggle_arm_mode(self):
        """Step between the arm modes and announce the new one. Nothing here moves differently
        yet: the arm commands stay joint commands until an IK node takes the ik mode."""
        self.arm_mode = ARM_MODES[(ARM_MODES.index(self.arm_mode) + 1) % len(ARM_MODES)]
        self._announce_arm_mode()

    def _announce_arm_mode(self):
        self._arm_mode_out.publish(String(data=self.arm_mode))
        self.get_logger().info(f"arm mode: {self.arm_mode}")

    def _reset_limiters(self):
        for limiter in self.limiters:
            limiter.reset()

    def mode_changed(self):
        self._reset_limiters()

    def context_changed(self):
        self._reset_limiters()

    def estop_changed(self):
        self._reset_limiters()
        if self.stop_unsent:
            self.get_logger().error("STOP NOT SENT, sending again")
        else:
            self.get_logger().warn("E-STOP ON" if self.estop else "e-stop released")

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
        if self.estop:
            self.send_arm({})
            return
        driving = self._may_move(not any(self.arm_targets.values()))
        self.send_arm(self.arm_targets if driving else {}, engaged=driving, braking=not driving)

    def _tick_drive(self):
        if self.estop:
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
