"""Start the brake and the operator input: the joystick, the keyboard window or a terminal.

ros2 launch rover_teleop teleop.launch.py                      # the brake, the keyboard window
ros2 launch rover_teleop teleop.launch.py input:=keyboard_terminal
ros2 launch rover_teleop teleop.launch.py input:=joy           # rover_joy launch file, teleop_joy
ros2 launch rover_teleop teleop.launch.py input:=none          # the brake alone
ros2 launch rover_teleop teleop.launch.py input:=joy brake:=false   # the brake runs elsewhere

The brake node is the one owner of safety/brake, so one launch on the network starts it. The rover
keeps it on its own computer (tools/pi/rover.sh), where a lost link cannot take it away; an input
on another computer then runs with brake:=false. Without a brake node the drive counts the brake as
released and moves on the first command, with no way to brake. The node starts released, and is
started again 1 s after it dies. Meanwhile the nodes that follow keep the last state they heard.
The new node starts released, so a stop that was on before the death is gone.

One input controls everything: drive, steering mode, arm and brake. The choices exclude one
another, so only one node publishes the command topics. input:=joy includes joy.launch.py of
rover_joy with the same params, late_params, names and use_sim_time, and then starts teleop_joy.

The nodes send cmd_vel_teleop and arm/jog, and call safety/brake_request, mobility/set_steer_mode
and arm/set_mode.
The drive is rover_bringup mobility.launch.py and the arm rover_arm_control arm_nodes.launch.py,
each started on its own. The nodes run on wall time unless use_sim_time:=true, though the timing
of the brake's hold-off is a person's. The brake's files are configs/mobility/limits.yaml, then
config/brake.yaml.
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
from rover_configs import ConfigFiles
from rover_node_kit.launch.node_settings import NodeSettings
from rover_teleop.launching.teleop_files import TeleopFiles

# input -> (executable, device of its files)
INPUTS = {
    "keyboard": ("teleop_rover_gui", "keyboard"),
    "keyboard_terminal": ("teleop_rover", "keyboard"),
    "joy": ("teleop_joy", "xbox"),
}
NO_INPUT = "none"
RESPAWN_DELAY = 1.0  # s, of the brake
SETTINGS = ("params", "late_params", "names", "use_sim_time")  # the NodeSettings arguments


class TeleopLaunch:
    """The launch description of the brake and the operator input."""

    def description(self):
        """Arguments input, brake and keyboard_prefix and the four NodeSettings ones, then the
        nodes."""
        arguments = [
            DeclareLaunchArgument(
                "input",
                default_value="keyboard",
                choices=[*INPUTS, NO_INPUT],
                description="who controls the rover: keyboard window or terminal, joystick, nobody",
            ),
            DeclareLaunchArgument(
                "brake",
                default_value="true",
                choices=["true", "false"],
                description="start the brake node; false when one runs already",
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
        settings = NodeSettings.read(context)
        kind = LaunchConfiguration("input").perform(context)
        wanted = LaunchConfiguration("brake").perform(context) == "true"
        brake = [self._brake(settings)] if wanted else []
        return [*brake, *self._input(kind, settings, context)]

    @staticmethod
    def _brake(settings):
        limits = ConfigFiles().path("mobility/limits.yaml")
        own = Path(get_package_share_directory("rover_teleop")) / "config" / "brake.yaml"
        return Node(
            package="rover_teleop",
            executable="brake",
            name="brake",
            output="screen",
            parameters=settings.parameters([str(limits), str(own)]),
            remappings=list(settings.renames),
            respawn=True,
            respawn_delay=RESPAWN_DELAY,
        )

    def _input(self, kind, settings, context):
        """The nodes of one operator input, none for input:=none."""
        if kind == NO_INPUT:
            return []
        executable, device = INPUTS[kind]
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
