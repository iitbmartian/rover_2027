"""Start this package's drive nodes alone, with their values and names from config/.

ros2 launch rover_drive_control mobility_nodes.launch.py
ros2 launch rover_drive_control mobility_nodes.launch.py model:=true

Needs an adapter that gives wheel feedback, and the e-stop node: without it the drive counts as
stopped. The whole stack of a target is started by rover_bringup mobility.launch.py.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from rover_drive_control.settings import PACKAGE, PackageFiles


class MobilityNodesLaunch:
    """The launch description of the drive nodes."""

    NODES = ("swerve_kinematics", "wheel_controller", "wheel_odometry")

    def __init__(self, files):
        self._files = files

    def description(self):
        """The three drive nodes, and model_joints with model:=true."""
        model = IfCondition(LaunchConfiguration("model"))
        argument = DeclareLaunchArgument(
            "model", default_value="false", description="also publish joint_states of the model"
        )
        nodes = [self._node(name) for name in self.NODES]
        return LaunchDescription([argument, *nodes, self._node("model_joints", condition=model)])

    def _node(self, name, **options):
        return Node(
            package=PACKAGE,
            executable=name,
            name=name,
            output="screen",
            parameters=self._files.parameters(name),
            remappings=self._files.remappings(name),
            **options,
        )


def generate_launch_description():
    """Entry point of ros2 launch."""
    return MobilityNodesLaunch(PackageFiles()).description()
