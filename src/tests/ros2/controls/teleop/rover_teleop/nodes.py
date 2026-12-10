"""The operator nodes as the launch files start them: with the parameter files of their device."""

from rclpy.parameter import Parameter
from rover_teleop.keyboard.keyboard_node import KeyboardNode
from rover_teleop.launching.teleop_files import TeleopFiles
from rover_teleop.mapping.joy_mapper_node import JoyMapperNode

KEYBOARD_ARGS = TeleopFiles("keyboard").cli_args()
JOYSTICK_ARGS = TeleopFiles("xbox").cli_args()


def keyboard():
    """A KeyboardNode with its files."""
    return KeyboardNode(cli_args=KEYBOARD_ARGS)


# The layout the behaviour tests are written for: one context at a time with a switch button, the
# dead man held, and each arm joint on one axis. The F310 file is checked by test_f310_mapping.
CLASSIC = {
    "drive_and_arm": False,
    "square_stick": False,
    "require_deadman": True,
    "axis_wz": 3,
    "axis_wrist_l": 0,
    "axis_wrist_r": 3,
    "axis_base_1": -1,
    "axis_base_2": -1,
    "axis_shoulder": 1,
    "axis_elbow": 4,
    "axis_gripper": 7,
    "axis_gripper_servo": 6,
    "triggers_elbow": [-1, -1],
    "buttons_wrist_rotate": [-1, -1],
    "buttons_wrist_tilt": [-1, -1],
    "button_deadman": 4,
    "button_estop": 1,
    "button_mode": 0,
    "button_context": 7,
    "button_scale_down": -1,
}


def joystick(f310=False, **overrides):
    """A JoyMapperNode with its files: the F310 file as it is, or the classic layout."""
    values = {**({} if f310 else CLASSIC), **overrides}
    given = [Parameter(name, value=value) for name, value in values.items()]
    return JoyMapperNode(cli_args=JOYSTICK_ARGS, parameter_overrides=given)


class SecondKeyboard(KeyboardNode):
    """A second teleop on the same stack, with a name of its own."""

    def __init__(self):
        super().__init__("teleop_second", cli_args=KEYBOARD_ARGS)
