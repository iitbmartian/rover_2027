"""Publish the rover model: robot_state_publisher with rover.urdf.xacro.

ros2 launch rover_description description.launch.py
ros2 launch rover_description description.launch.py use_sim_time:=true

It publishes robot_description and the fixed frames of the model under base_footprint. The moving
wheel joints come from mobility/joint_states, which every target's adapter publishes under the
names of the model (fl_steer ... br_drive). The four suspension joints are fixed here: no target
but Gazebo measures them. Gazebo has its model spawned by rover_bringup sim.launch.py, which starts
its own publisher on the simulator's joint states.
`names:=<file>` renames topics: a YAML file `names: {name in the code: name to use}`.
"""

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

# the joint states of the drive, as rover_node_kit names them (this package does not depend on it)
JOINT_STATES = "mobility/joint_states"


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
        text = ParameterValue(
            Command(["xacro ", model, " fixed_rockers:=true ros2_control:=false"]), value_type=str
        )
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
        """The remappings of the publisher: it reads the drive's joint states, and `path` may
        rename any topic."""
        names = {}
        if path:
            with open(path, encoding="utf-8") as file:
                names = yaml.safe_load(file)["names"]
        remappings = [(old, new) for old, new in names.items() if old != new]
        return [("joint_states", names.get(JOINT_STATES, JOINT_STATES)), *remappings]


def generate_launch_description():
    """Entry point of ros2 launch."""
    return DescriptionLaunch().description()
