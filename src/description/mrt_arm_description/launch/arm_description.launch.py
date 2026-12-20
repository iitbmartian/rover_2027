"""Publish the model of the arm, moved by arm/joint_states.

ros2 launch mrt_arm_description arm_description.launch.py
ros2 launch mrt_arm_description arm_description.launch.py use_sim_time:=true

It starts arm_model_joints (joint_state_publisher), which fills the joints nobody measures yet with
0 and puts all of them on arm/model_joint_states, and arm_state_publisher (robot_state_publisher),
which makes the transforms. The arm and the rover both have a link base_link, so every frame of the
arm starts with arm/, such as arm/base_link, and the model is on arm/robot_description. Where the
arm sits on the rover is not measured yet: no transform joins the two models.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

JOINT_STATES = "arm/joint_states"  # the measured joints, from arm_joints or a simulator's adapter
ALL_JOINTS = "arm/model_joint_states"  # the same, and 0 for the others; for the transforms alone
FRAME_PREFIX = "arm/"


class ArmDescriptionLaunch:
    """The launch description of the arm's model."""

    def description(self):
        """The clock argument, then the two publishers."""
        clock = DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            choices=["true", "false"],
            description="use /clock instead of wall time",
        )
        return LaunchDescription([clock, OpaqueFunction(function=self._start)])

    @staticmethod
    def _start(context):
        sim_time = LaunchConfiguration("use_sim_time").perform(context) == "true"
        share = Path(get_package_share_directory("mrt_arm_description"))
        urdf = share / "urdf" / "mrt_arm.urdf"
        return [
            Node(
                package="joint_state_publisher",
                executable="joint_state_publisher",
                name="arm_model_joints",
                arguments=[str(urdf)],
                parameters=[{"source_list": [JOINT_STATES], "use_sim_time": sim_time}],
                remappings=[("joint_states", ALL_JOINTS)],
            ),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                name="arm_state_publisher",
                parameters=[
                    {
                        "robot_description": urdf.read_text(encoding="utf-8"),
                        "frame_prefix": FRAME_PREFIX,
                        "use_sim_time": sim_time,
                    }
                ],
                remappings=[
                    ("joint_states", ALL_JOINTS),
                    ("robot_description", "arm/robot_description"),
                ],
            ),
        ]


def generate_launch_description():
    """Entry point of ros2 launch."""
    return ArmDescriptionLaunch().description()
