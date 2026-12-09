"""Publish the rover model: robot_state_publisher with rover.urdf.xacro.

ros2 launch rover_description description.launch.py
ros2 launch rover_description description.launch.py use_sim_time:=true

It publishes robot_description and the fixed frames of the model under base_footprint. The moving
joints come from joint_states: model_joints of rover_drive_control or the simulator's controllers.
Gazebo has its model spawned by rover_bringup sim.launch.py, which starts its own publisher.
`names:=<file>` renames topics: a YAML file `names: {name in the code: name to use}`.
"""

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


class DescriptionLaunch:
    """The launch description of the robot state publisher."""

    def description(self):
        """Arguments use_sim_time and names, then robot_state_publisher with the model."""
        arguments = [
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                choices=["true", "false"],
                description="use /clock instead of wall time",
            ),
            DeclareLaunchArgument(
                "names", default_value="", description="YAML file `names: {old: new}` of renames"
            ),
        ]
        return LaunchDescription([*arguments, OpaqueFunction(function=self._start)])

    def _start(self, context):
        model = PathJoinSubstitution(
            [FindPackageShare("rover_description"), "urdf", "rover.urdf.xacro"]
        )
        text = ParameterValue(Command(["xacro ", model]), value_type=str)
        use_sim_time = LaunchConfiguration("use_sim_time").perform(context) == "true"
        return [
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                name="robot_state_publisher",
                output="screen",
                parameters=[{"robot_description": text, "use_sim_time": use_sim_time}],
                remappings=self._renames(LaunchConfiguration("names").perform(context)),
            )
        ]

    @staticmethod
    def _renames(path):
        if not path:
            return []
        with open(path, encoding="utf-8") as file:
            names = yaml.safe_load(file)["names"]
        return [(old, new) for old, new in names.items() if old != new]


def generate_launch_description():
    """Entry point of ros2 launch."""
    return DescriptionLaunch().description()
