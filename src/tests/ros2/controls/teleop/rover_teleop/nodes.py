"""The operator nodes as the launch files start them: with the parameter files of their device."""

from rover_teleop.keyboard.keyboard_node import KeyboardNode
from rover_teleop.launching.teleop_files import TeleopFiles
from rover_teleop.mapping.joy_mapper_node import JoyMapperNode

KEYBOARD_ARGS = TeleopFiles("keyboard").cli_args()
JOYSTICK_ARGS = TeleopFiles("xbox").cli_args()


def keyboard():
    """A KeyboardNode with its files."""
    return KeyboardNode(cli_args=KEYBOARD_ARGS)


def joystick():
    """A JoyMapperNode with its files."""
    return JoyMapperNode(cli_args=JOYSTICK_ARGS)


class SecondKeyboard(KeyboardNode):
    """A second teleop on the same stack, with a name of its own."""

    def __init__(self):
        super().__init__("teleop_second", cli_args=KEYBOARD_ARGS)
