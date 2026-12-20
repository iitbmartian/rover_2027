"""Publish the rover model: robot_state_publisher with rover.urdf.xacro.

ros2 launch rover_description description.launch.py
ros2 launch rover_description description.launch.py use_sim_time:=true
ros2 launch rover_description description.launch.py joint_states:=gz/joint_states \\
    model_arguments:="fixed_rockers:=false ros2_control:=true"

It publishes robot_description and the fixed frames of the model under base_footprint. The moving
wheel joints come from mobility/joint_states, which every target's adapter publishes under the
names of the model (fl_steer ... br_drive). The four suspension joints are fixed here: no target
but Gazebo measures them. For Gazebo, rover_bringup joints.launch.py gives the simulator's xacro
arguments (model_arguments) and the topic of its joint states (joint_states).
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
MODEL_ARGUMENTS = "fixed_rockers:=true ros2_control:=false"  # the xacro arguments of the rover


class DescriptionLaunch:
    """The launch description of the robot state publisher."""

    def description(self):
        """The arguments, then robot_state_publisher with the model."""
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
            DeclareLaunchArgument(
                "model_arguments",
                default_value="",
                description=f"xacro arguments of the model, name:=value with blanks; empty: "
                f"{MODEL_ARGUMENTS}",
            ),
            DeclareLaunchArgument(
                "joint_states",
                default_value="",
                description=f"topic the joints of the model come from; empty: {JOINT_STATES}",
            ),
        ]
        return LaunchDescription([*arguments, OpaqueFunction(function=self._start)])

    def _start(self, context):
        model = PathJoinSubstitution(
            [FindPackageShare("rover_description"), "urdf", "rover.urdf.xacro"]
        )
        arguments = LaunchConfiguration("model_arguments").perform(context) or MODEL_ARGUMENTS
        text = ParameterValue(Command(["xacro ", model, " ", arguments]), value_type=str)
        joint_states = LaunchConfiguration("joint_states").perform(context) or JOINT_STATES
        use_sim_time = LaunchConfiguration("use_sim_time").perform(context) == "true"
        return [
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                name="robot_state_publisher",
                output="screen",
                parameters=[{"robot_description": text, "use_sim_time": use_sim_time}],
                remappings=self._renames(
                    LaunchConfiguration("names").perform(context), joint_states
                ),
            )
        ]

    @staticmethod
    def _renames(path, joint_states=JOINT_STATES):
        """The remappings of the publisher: it reads the topic `joint_states`, and `path` may
        rename any topic."""
        names = {}
        if path:
            with open(path, encoding="utf-8") as file:
                names = yaml.safe_load(file)["names"]
        remappings = [(old, new) for old, new in names.items() if old != new]
        return [("joint_states", names.get(joint_states, joint_states)), *remappings]


def generate_launch_description():
    """Entry point of ros2 launch."""
    return DescriptionLaunch().description()
