"""Start the operator input: the joystick, the keyboard window or the keyboard in a terminal.

ros2 launch rover_teleop teleop.launch.py                      # the keyboard window
ros2 launch rover_teleop teleop.launch.py input:=keyboard_terminal
ros2 launch rover_teleop teleop.launch.py input:=joy           # rover_joy launch file, teleop_joy

One input controls everything: drive, steering mode, arm and brake. The choices exclude one
another, so only one node publishes the command topics. input:=joy includes joy.launch.py of
rover_joy with the same params, late_params, names and use_sim_time, and then starts teleop_joy.

The nodes send cmd_vel_teleop and arm/jog, and call safety/brake_request, mobility/set_steer_mode
and arm/set_mode.
They need twist_mux, swerve_kinematics and the brake node of rover_safety running to have an effect
on the drive, and arm_joint_control and arm_boards of rover_arm_control for the arm: the launch of
the whole stack is rover_bringup mobility.launch.py. The nodes run on wall time unless
use_sim_time:=true.
The arguments params, late_params, names and use_sim_time are those of NodeSettings in
rover_node_kit.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from rover_node_kit.launch.node_settings import NodeSettings
from rover_teleop.launching.teleop_files import TeleopFiles

# input -> (executable, device of its files)
INPUTS = {
    "keyboard": ("teleop_rover_gui", "keyboard"),
    "keyboard_terminal": ("teleop_rover", "keyboard"),
    "joy": ("teleop_joy", "xbox"),
}
SETTINGS = ("params", "late_params", "names", "use_sim_time")  # the NodeSettings arguments


class TeleopLaunch:
    """The launch description of the operator input."""

    def description(self):
        """Arguments input and keyboard_prefix and the four NodeSettings ones, then the nodes."""
        arguments = [
            DeclareLaunchArgument(
                "input",
                default_value="keyboard",
                choices=list(INPUTS),
                description="who controls the rover: keyboard window or terminal, joystick",
            ),
            DeclareLaunchArgument(
                "keyboard_prefix",
                default_value="gnome-terminal --wait --",
                description="terminal command that keyboard_terminal runs in",
            ),
        ]
        return LaunchDescription(
            [*arguments, *NodeSettings.arguments(), OpaqueFunction(function=self._start)]
        )

    def _start(self, context):
        kind = LaunchConfiguration("input").perform(context)
        executable, device = INPUTS[kind]
        settings = NodeSettings.read(context)
        node = Node(
            package="rover_teleop",
            executable=executable,
            name=executable,
            output="screen",
            parameters=settings.parameters(TeleopFiles(device).list()),
            remappings=self._renames(kind, settings),
            prefix=self._prefix(kind, context),
        )
        return [*self._joystick(kind, context), node]

    @staticmethod
    def _renames(kind, settings):
        """The names given, and for the joystick also the topic name of rover_joy, so that the
        driver and teleop_joy agree on it."""
        own = {}
        if kind == "joy":
            names = Path(get_package_share_directory("rover_joy")) / "config" / "names.yaml"
            own = dict(NodeSettings.renames_of(str(names)))
        return list({**own, **dict(settings.renames)}.items())

    @staticmethod
    def _prefix(kind, context):
        """The terminal that the keyboard in a terminal runs in, none for the others."""
        if kind != "keyboard_terminal":
            return None
        return LaunchConfiguration("keyboard_prefix").perform(context) or None

    @staticmethod
    def _joystick(kind, context):
        """The launch file of the joystick driver, with the arguments this one was given."""
        if kind != "joy":
            return []
        path = Path(get_package_share_directory("rover_joy")) / "launch" / "joy.launch.py"
        given = {name: LaunchConfiguration(name).perform(context) for name in SETTINGS}
        return [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(path)), launch_arguments=given.items()
            )
        ]


def generate_launch_description():
    """Entry point of ros2 launch."""
    return TeleopLaunch().description()
