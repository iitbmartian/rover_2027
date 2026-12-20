"""Start arm_joints, the shoulder and the elbow of the real arm as joints, and the model they move.

ros2 launch rover_joints arm_joints.launch.py
ros2 launch rover_joints arm_joints.launch.py model:=false
ros2 launch rover_joints arm_joints.launch.py params:=/path/one.yaml

It turns the estimates of the two ODrives into arm/joint_states, and arm/joint_cmd into the axis
commands on hw/<b>/controls_command, so it needs the board nodes of rover_can_boards. With no
controls running the joints stay at rest on their mechanical brakes. The command mux of a board lets
the Bench go first.

Its files are arm.yaml and calibration/zero.yaml of configs/joints/arm, then the arguments params,
late_params, names and use_sim_time of NodeSettings in rover_node_kit. configs/arm/names.yaml
renames its topics, as those of the arm controls. A node that was asked to stop comes back, so that
a tool can restart it with new files; one that crashed stays down.
"""

from functools import partial
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from rover_configs import ConfigFiles
from rover_node_kit.launch.node_settings import NodeSettings
from rover_node_kit.launch.restartable_node import RestartableNode
from rover_node_kit.launch.settings_files import SettingsFiles

FILES = ("joints/arm/arm.yaml", "joints/arm/calibration/zero.yaml")  # below configs/
NAMES = "arm/names.yaml"  # below configs/: the arm controls use the same names


class ArmJointsLaunch:
    """The launch description of the arm joints of the real rover."""

    def description(self):
        """The arguments, then arm_joints and the model."""
        model = DeclareLaunchArgument(
            "model",
            default_value="true",
            choices=["true", "false"],
            description="also publish the model of the arm and its transforms",
        )
        return LaunchDescription(
            [model, *NodeSettings.arguments(), OpaqueFunction(function=self._start)]
        )

    def _start(self, context):
        settings = NodeSettings.read(context)
        SettingsFiles.refuse_renamed_nodes(settings.params)
        actions = RestartableNode.actions(partial(self._joints, settings))
        if LaunchConfiguration("model").perform(context) == "true":
            actions = [*actions, self._model(settings)]
        return actions

    @staticmethod
    def _joints(settings):
        own = [str(ConfigFiles().path(name)) for name in FILES]
        renames = dict(NodeSettings.renames_of(str(ConfigFiles().path(NAMES))))
        renames.update(settings.renames)
        return Node(
            package="rover_joints",
            executable="arm_joints",
            name="arm_joints",
            output="screen",
            parameters=settings.parameters(own),
            remappings=list(renames.items()),
        )

    @staticmethod
    def _model(settings):
        share = Path(get_package_share_directory("mrt_arm_description"))
        path = share / "launch" / "arm_description.launch.py"
        clock = "true" if settings.use_sim_time else "false"
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(path)),
            launch_arguments={"use_sim_time": clock}.items(),
        )


def generate_launch_description():
    """Entry point of ros2 launch."""
    return ArmJointsLaunch().description()
