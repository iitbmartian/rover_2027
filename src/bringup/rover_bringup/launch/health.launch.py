"""The health reporting of the rover: the power box bridge, the computer monitor and the verdicts.

    ros2 launch rover_bringup health.launch.py
    ros2 launch rover_bringup health.launch.py nodes:=computer_monitor,computer_health \
        computer:=jetson

It only includes health.launch.py of rover_health, which owns the nodes, and passes its arguments
on: nodes, computer and the four of NodeSettings (params, late_params, names, use_sim_time).
"""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from rover_node_kit.launch.node_settings import NodeSettings

PASSED_ON = ("nodes", "computer", "params", "late_params", "names", "use_sim_time")
NODES = "power_box_bridge,computer_monitor,power_health,computer_health,health_summary"


def generate_launch_description():
    """Entry point of ros2 launch."""
    declared = [
        DeclareLaunchArgument(
            "nodes", default_value=NODES, description="the health nodes to start"
        ),
        DeclareLaunchArgument("computer", default_value="pi", description="this computer"),
    ]
    own = {"nodes", "computer"}
    declared += [a for a in NodeSettings.arguments() if a.name not in own]
    path = get_package_share_directory("rover_health") + "/launch/health.launch.py"
    include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path),
        launch_arguments={name: LaunchConfiguration(name) for name in PASSED_ON}.items(),
    )
    return LaunchDescription([*declared, include])
